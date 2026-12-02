//! Camera -> H.264/H.265 and mic -> Opus senders, plus audio playback.
//! Everything links statically or uses APIs that ship with Windows (Media Foundation, WASAPI).

use crate::codec::{self, Codec, Encoder, Yuv};
use crate::{AUDIO, Shared, Stream, VIDEO, encode, now_us};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, Sample, SizedSample};
use eframe::egui::ColorImage;
use nokhwa::Camera;
use nokhwa::pixel_format::RgbFormat;
use nokhwa::utils::{
    ApiBackend, CameraFormat, CameraIndex, FrameFormat, RequestedFormat, RequestedFormatType,
    Resolution,
};
use openh264::formats::{RgbSliceU8, YUVBuffer};
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub const VHDR: usize = 6; // codec 1 | key 1 | frag idx 2 | frag count 2
const CHUNK: usize = 1150; // keeps every UDP payload under ~1200 bytes so the modem never fragments
pub const AUDIO_RATE: u32 = 48_000;
const OPUS_FRAME: usize = 960; // 20 ms

pub struct Preset {
    pub name: &'static str,
    pub w: usize,
    pub h: usize,
    pub fps: f32,
    pub kbps: u32,
}

pub const PRESETS: [Preset; 5] = [
    Preset {
        name: "144p",
        w: 256,
        h: 144,
        fps: 15.0,
        kbps: 100,
    },
    Preset {
        name: "240p",
        w: 424,
        h: 240,
        fps: 15.0,
        kbps: 250,
    },
    Preset {
        name: "360p",
        w: 640,
        h: 360,
        fps: 20.0,
        kbps: 500,
    },
    Preset {
        name: "480p",
        w: 848,
        h: 480,
        fps: 25.0,
        kbps: 1000,
    },
    Preset {
        name: "720p",
        w: 1280,
        h: 720,
        fps: 30.0,
        kbps: 2000,
    },
];

pub fn list_cameras() -> Vec<String> {
    nokhwa::query(ApiBackend::Auto)
        .map(|v| v.iter().map(|c| c.human_name()).collect())
        .unwrap_or_default()
}

/// Center-crop `src` (RGB8) to the destination aspect ratio, then nearest-neighbour scale.
// shortcut: nearest-neighbour aliases a little when shrinking 720p->144p; swap for a box filter if it bothers anyone
pub fn scale_crop(src: &[u8], sw: usize, sh: usize, dw: usize, dh: usize) -> Vec<u8> {
    let (cw, ch) = if sw * dh > sh * dw {
        (sh * dw / dh, sh)
    } else {
        (sw, sw * dh / dw)
    };
    let (x0, y0) = ((sw - cw) / 2, (sh - ch) / 2);
    let mut out = Vec::with_capacity(dw * dh * 3);
    for y in 0..dh {
        let row = (y0 + y * ch / dh) * sw;
        for x in 0..dw {
            let i = (row + x0 + x * cw / dw) * 3;
            out.extend_from_slice(&src[i..i + 3]);
        }
    }
    out
}

/// Moving colour bars + a sweeping white bar: motion makes the encoder work and freezes are obvious.
pub fn test_pattern(w: usize, h: usize, t: u32) -> Vec<u8> {
    const BARS: [[u8; 3]; 7] = [
        [192, 192, 192],
        [192, 192, 0],
        [0, 192, 192],
        [0, 192, 0],
        [192, 0, 192],
        [192, 0, 0],
        [0, 0, 192],
    ];
    let sweep = (t as usize * 4) % w;
    let mut out = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        for x in 0..w {
            let c = if x.abs_diff(sweep) < w / 40 + 2 {
                [255, 255, 255]
            } else if y > h * 3 / 4 {
                let v = ((x + t as usize * 2) * 255 / w) as u8; // scrolling gradient
                [v, v, v]
            } else {
                BARS[(x * 7 / w + t as usize / 30) % 7]
            };
            out.extend_from_slice(&c);
        }
    }
    out
}

pub fn open_camera(idx: u32) -> Result<Camera, String> {
    let want = CameraFormat::new(Resolution::new(1280, 720), FrameFormat::MJPEG, 30);
    let mut cam = Camera::new(
        CameraIndex::Index(idx),
        RequestedFormat::new::<RgbFormat>(RequestedFormatType::Closest(want)),
    )
    .or_else(|_| {
        Camera::new(
            CameraIndex::Index(idx),
            RequestedFormat::new::<RgbFormat>(RequestedFormatType::AbsoluteHighestFrameRate),
        )
    })
    .map_err(|e| e.to_string())?;
    cam.open_stream().map_err(|e| e.to_string())?;
    Ok(cam)
}

/// Camera loop: capture -> crop/scale to preset -> preview -> H.264/H.265 -> fragments, one copy each.
pub fn camera_thread(st: Shared) {
    let mut cams = list_cameras();
    let n_real = cams.len();
    cams.push("Test pattern (no camera)".into());
    {
        let mut s = st.lock().unwrap();
        // restore the camera saved in settings by name; otherwise the first one (or the test pattern)
        s.cam_idx = cams.iter().position(|c| *c == s.cam_pref).unwrap_or(0) as u32;
        s.cameras = cams;
    }
    let (mut active, mut pattern_t) = (false, 0u32);
    let mut cam: Option<(u32, Camera)> = None;
    let mut enc: Option<((Codec, usize, u32), Box<dyn Encoder>)> = None;
    let mut frame_id = 0u32;
    let mut next_due = Instant::now();
    loop {
        let (on, idx, preset, kbps, sending, force_key, me, vcodec) = {
            let mut s = st.lock().unwrap();
            (
                s.cam_on,
                s.cam_idx,
                s.preset,
                s.video_kbps,
                s.send_video,
                std::mem::take(&mut s.force_key),
                s.me,
                s.codec,
            )
        };
        if !on {
            if std::mem::take(&mut active) {
                cam = None;
                let mut s = st.lock().unwrap();
                s.preview = None;
                s.cam_status = "Camera off".into();
            }
            thread::sleep(Duration::from_millis(100));
            continue;
        }
        active = true;
        let p = &PRESETS[preset];
        let interval = Duration::from_secs_f32(1.0 / p.fps);
        let rgb = if idx as usize >= n_real {
            // synthetic source: same encode/send path, no camera needed
            if cam.take().is_some() || !st.lock().unwrap().cam_status.starts_with("Test") {
                st.lock().unwrap().cam_status = "Test pattern".into();
            }
            thread::sleep(next_due.saturating_duration_since(Instant::now()));
            next_due = (next_due + interval).max(Instant::now() - interval);
            pattern_t += 1;
            test_pattern(p.w, p.h, pattern_t)
        } else {
            if cam.as_ref().is_none_or(|(i, _)| *i != idx) {
                cam = None; // close the old one first: Windows won't open the same camera twice
                match open_camera(idx) {
                    Ok(c) => {
                        let f = c.camera_format();
                        st.lock().unwrap().cam_status = format!("Camera {}x{} {:?}", f.width(), f.height(), f.format()) /* driver-reported fps is unreliable on Media Foundation */;
                        cam = Some((idx, c));
                    }
                    Err(e) => {
                        let mut s = st.lock().unwrap();
                        s.cam_status = format!("Camera error: {e}");
                        s.cam_on = false;
                        continue;
                    }
                }
            }
            let c = &mut cam.as_mut().unwrap().1;
            let buf = match c.frame() {
                Ok(b) => b,
                Err(e) => {
                    st.lock().unwrap().cam_status = format!("Camera read error: {e}");
                    cam = None;
                    thread::sleep(Duration::from_millis(500));
                    continue;
                }
            };
            // pace to the preset fps; camera.frame() blocks until the next camera frame
            let now = Instant::now();
            if now + Duration::from_millis(5) < next_due {
                continue;
            }
            next_due = (next_due + interval).max(now - interval);
            let Ok(img) = buf.decode_image::<RgbFormat>() else {
                continue;
            };
            let (sw, sh) = (img.width() as usize, img.height() as usize);
            scale_crop(img.as_raw(), sw, sh, p.w, p.h)
        };
        let (sock, targets) = {
            let mut s = st.lock().unwrap();
            s.preview = Some(ColorImage::from_rgb([p.w, p.h], &rgb));
            s.route(Stream::Video)
        };
        let Some(sock) = sock.filter(|_| sending && !targets.is_empty()) else {
            continue;
        };
        if enc
            .as_ref()
            .is_none_or(|(k, _)| *k != (vcodec, preset, kbps))
        {
            match codec::new_encoder(vcodec, p.w, p.h, p.fps, kbps) {
                Ok(e) => enc = Some(((vcodec, preset, kbps), e)),
                Err(e) => {
                    st.lock().unwrap().cam_status = format!("Encoder error: {e}");
                    continue;
                }
            }
        }
        let e = &mut enc.as_mut().unwrap().1;
        if force_key {
            e.force_key();
        }
        let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(&rgb, (p.w, p.h)));
        let Some((data, key)) = e.encode(&Yuv::from_source(&yuv)) else {
            continue; // rate control skipped this frame
        };
        let chunks: Vec<&[u8]> = data.chunks(CHUNK).collect();
        let mut sent = 0u64;
        for (i, part) in chunks.iter().enumerate() {
            let mut body = Vec::with_capacity(VHDR + part.len());
            body.extend_from_slice(&[vcodec as u8, key as u8]);
            body.extend_from_slice(&(i as u16).to_le_bytes());
            body.extend_from_slice(&(chunks.len() as u16).to_le_bytes());
            body.extend_from_slice(part);
            let pkt = encode(VIDEO, me, frame_id, now_us(), &body);
            for a in &targets {
                if sock.send_to(&pkt, a).is_ok() {
                    sent += pkt.len() as u64;
                }
            }
        }
        frame_id = frame_id.wrapping_add(1);
        st.lock().unwrap().tx_vbytes += sent;
    }
}

/// Streaming linear resampler (mono). Good enough for speech; keeps phase across calls.
pub struct Resampler {
    step: f64,
    pos: f64,
    prev: f32,
}

impl Resampler {
    pub fn new(from: u32, to: u32) -> Self {
        Resampler {
            step: from as f64 / to as f64,
            pos: 0.0,
            prev: 0.0,
        }
    }
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        let n = input.len();
        if n == 0 {
            return;
        }
        let at = |i: usize| if i == 0 { self.prev } else { input[i - 1] };
        while self.pos < n as f64 {
            let i = self.pos as usize;
            let f = (self.pos - i as f64) as f32;
            out.push(at(i) * (1.0 - f) + at(i + 1) * f);
            self.pos += self.step;
        }
        self.pos -= n as f64;
        self.prev = input[n - 1];
    }
}

fn dev_name(d: &cpal::Device) -> String {
    d.description()
        .map(|x| x.name().to_string())
        .unwrap_or_default()
}

pub fn list_devices(input: bool) -> Vec<String> {
    let host = cpal::default_host();
    let devs = if input {
        host.input_devices()
            .map(|d| d.map(|x| dev_name(&x)).collect())
    } else {
        host.output_devices()
            .map(|d| d.map(|x| dev_name(&x)).collect())
    };
    devs.unwrap_or_default()
}

/// `None` = the Windows default device.
fn find_device(input: bool, name: Option<&str>) -> Result<cpal::Device, String> {
    let host = cpal::default_host();
    match name {
        None => if input {
            host.default_input_device()
        } else {
            host.default_output_device()
        }
        .ok_or_else(|| "no default device".into()),
        Some(n) => {
            let found = if input {
                host.input_devices()
                    .ok()
                    .and_then(|mut d| d.find(|x| dev_name(x) == n))
            } else {
                host.output_devices()
                    .ok()
                    .and_then(|mut d| d.find(|x| dev_name(x) == n))
            };
            found.ok_or_else(|| format!("'{n}' not found (unplugged?)"))
        }
    }
}

/// Mic capture -> mono 48 kHz chunks on `tx`. Returns the stream, which must stay alive.
pub fn start_input(
    name: Option<&str>,
    tx: Sender<Vec<f32>>,
    level: Arc<AtomicU32>,
) -> Result<cpal::Stream, String> {
    let dev = find_device(true, name)?;
    let cfg = dev.default_input_config().map_err(|e| e.to_string())?;
    let (ch, rate) = (cfg.channels() as usize, cfg.sample_rate());
    let stream = match cfg.sample_format() {
        cpal::SampleFormat::F32 => build_input::<f32>(&dev, cfg.config(), ch, rate, tx, level),
        cpal::SampleFormat::I16 => build_input::<i16>(&dev, cfg.config(), ch, rate, tx, level),
        cpal::SampleFormat::I32 => build_input::<i32>(&dev, cfg.config(), ch, rate, tx, level),
        f => return Err(format!("unsupported mic format {f:?}")),
    }?;
    stream.play().map_err(|e| e.to_string())?;
    Ok(stream)
}

fn build_input<T: SizedSample>(
    dev: &cpal::Device,
    cfg: cpal::StreamConfig,
    ch: usize,
    rate: u32,
    tx: Sender<Vec<f32>>,
    level: Arc<AtomicU32>,
) -> Result<cpal::Stream, String>
where
    f32: FromSample<T>,
{
    let mut rs = Resampler::new(rate, AUDIO_RATE);
    dev.build_input_stream(
        cfg,
        move |data: &[T], _: &cpal::InputCallbackInfo| {
            let mono: Vec<f32> = data.chunks(ch).map(|f| f32::from_sample(f[0])).collect();
            let peak = mono.iter().fold(0f32, |m, v| m.max(v.abs()));
            level.store(peak.to_bits(), Ordering::Relaxed);
            let mut out = Vec::with_capacity(mono.len() * 2);
            rs.process(&mono, &mut out);
            let _ = tx.send(out);
        },
        |e| eprintln!("mic error: {e}"),
        None,
    )
    .map_err(|e| e.to_string())
}

/// Opus-encode 20 ms frames from the mic and send them to every live peer.
pub fn audio_send_thread(st: Shared, rx: Receiver<Vec<f32>>) {
    let mut enc = opus::Encoder::new(AUDIO_RATE, opus::Channels::Mono, opus::Application::Voip)
        .expect("opus encoder");
    let _ = enc.set_bitrate(opus::Bitrate::Bits(24_000));
    let _ = enc.set_inband_fec(true);
    let _ = enc.set_packet_loss_perc(10);
    let (mut pcm, mut out, mut seq) = (Vec::<f32>::new(), [0u8; 1500], 0u32);
    for chunk in rx {
        pcm.extend(chunk);
        while pcm.len() >= OPUS_FRAME {
            let frame: Vec<f32> = pcm.drain(..OPUS_FRAME).collect();
            let (send, me, (sock, targets)) = {
                let s = st.lock().unwrap();
                (s.send_audio, s.me, s.route(Stream::Audio))
            };
            let Some(sock) = sock.filter(|_| send && !targets.is_empty()) else {
                continue;
            };
            let Ok(n) = enc.encode_float(&frame, &mut out) else {
                continue;
            };
            let pkt = encode(AUDIO, me, seq, now_us(), &out[..n]);
            seq = seq.wrapping_add(1);
            let sent = targets
                .iter()
                .filter(|a| sock.send_to(&pkt, a).is_ok())
                .count();
            st.lock().unwrap().tx_abytes += (pkt.len() * sent) as u64;
        }
    }
}

#[derive(Default)]
pub struct PlayBuf {
    q: VecDeque<f32>,
    started: bool,
}

/// Per-peer playback queues at the speaker's sample rate, mixed in the output callback.
#[derive(Clone, Default)]
pub struct AudioOut {
    pub bufs: Arc<Mutex<HashMap<u32, PlayBuf>>>,
    pub rate: Arc<AtomicU32>, // changes when the user picks another speaker
    pub mute: Arc<AtomicBool>,
}

impl AudioOut {
    pub fn push(&self, node: u32, samples: &[f32]) {
        let rate = self.rate.load(Ordering::Relaxed) as usize;
        let mut b = self.bufs.lock().unwrap();
        let pb = b.entry(node).or_default();
        pb.q.extend(samples);
        // latency cap: if we fell >300 ms behind (clock drift, burst after RF stall), jump to 100 ms
        let (max, keep) = (rate * 3 / 10, rate / 10);
        if pb.q.len() > max {
            let drop = pb.q.len() - keep;
            pb.q.drain(..drop);
        }
    }
}

pub fn start_output(out: &AudioOut, name: Option<&str>) -> Result<cpal::Stream, String> {
    let dev = find_device(false, name)?;
    let cfg = dev.default_output_config().map_err(|e| e.to_string())?;
    out.rate.store(cfg.sample_rate(), Ordering::Relaxed);
    out.bufs.lock().unwrap().clear(); // queued audio was resampled for the old device's rate
    let ch = cfg.channels() as usize;
    let s = match cfg.sample_format() {
        cpal::SampleFormat::F32 => build_output::<f32>(&dev, cfg.config(), ch, out.clone()),
        cpal::SampleFormat::I16 => build_output::<i16>(&dev, cfg.config(), ch, out.clone()),
        cpal::SampleFormat::I32 => build_output::<i32>(&dev, cfg.config(), ch, out.clone()),
        f => return Err(format!("unsupported speaker format {f:?}")),
    }?;
    s.play().map_err(|e| e.to_string())?;
    Ok(s)
}

/// Mic + speaker selection. Streams are reopened when the selection changes.
pub struct AudioDevices {
    pub out: AudioOut,
    pub level: Arc<AtomicU32>,
    mic_tx: Sender<Vec<f32>>,
    mic: Option<cpal::Stream>,
    spk: Option<cpal::Stream>,
    pub mics: Vec<String>,
    pub spks: Vec<String>,
    pub mic_sel: Option<String>, // None = Windows default
    pub spk_sel: Option<String>,
    pub mic_err: String,
    pub spk_err: String,
}

impl AudioDevices {
    /// `mic_sel` / `spk_sel`: device names restored from settings (`None` = Windows default).
    pub fn new(mic_tx: Sender<Vec<f32>>, mic_sel: Option<String>, spk_sel: Option<String>) -> Self {
        let mut a = AudioDevices {
            out: AudioOut::default(),
            level: Default::default(),
            mic_tx,
            mic: None,
            spk: None,
            mics: vec![],
            spks: vec![],
            mic_sel,
            spk_sel,
            mic_err: String::new(),
            spk_err: String::new(),
        };
        a.out.rate.store(AUDIO_RATE, Ordering::Relaxed);
        a.refresh();
        a.open_mic();
        a.open_spk();
        a
    }

    pub fn refresh(&mut self) {
        self.mics = list_devices(true);
        self.spks = list_devices(false);
    }

    pub fn open_mic(&mut self) {
        self.mic = None; // release the old device first
        self.level.store(0, Ordering::Relaxed);
        match start_input(
            self.mic_sel.as_deref(),
            self.mic_tx.clone(),
            self.level.clone(),
        ) {
            Ok(s) => (self.mic, self.mic_err) = (Some(s), String::new()),
            Err(e) => self.mic_err = format!("Mic error: {e}"),
        }
    }

    pub fn open_spk(&mut self) {
        self.spk = None;
        match start_output(&self.out, self.spk_sel.as_deref()) {
            Ok(s) => (self.spk, self.spk_err) = (Some(s), String::new()),
            Err(e) => self.spk_err = format!("Speaker error: {e}"),
        }
    }
}

fn build_output<T: SizedSample + FromSample<f32>>(
    dev: &cpal::Device,
    cfg: cpal::StreamConfig,
    ch: usize,
    out: AudioOut,
) -> Result<cpal::Stream, String> {
    let prebuf = out.rate.load(Ordering::Relaxed) as usize * 6 / 100; // 60 ms jitter buffer before (re)starting a peer
    dev.build_output_stream(
        cfg,
        move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
            let mute = out.mute.load(Ordering::Relaxed);
            let mut bufs = out.bufs.lock().unwrap();
            for frame in data.chunks_mut(ch) {
                let mut s = 0.0f32;
                for b in bufs.values_mut() {
                    if !b.started {
                        b.started = b.q.len() >= prebuf;
                    }
                    if b.started {
                        match b.q.pop_front() {
                            Some(v) => s += v,
                            None => b.started = false,
                        }
                    }
                }
                let v = if mute { 0.0 } else { s.clamp(-1.0, 1.0) };
                frame.fill(T::from_sample(v));
            }
        },
        |e| eprintln!("speaker error: {e}"),
        None,
    )
    .map_err(|e| e.to_string())
}

/// Receive side state that lives only on the network thread.
pub struct Rx {
    pub out: AudioOut,
    pub video_tx: Sender<(u32, Codec, Vec<u8>)>,
    audio: HashMap<u32, (opus::Decoder, Resampler, u32, Option<u32>)>,
}

impl Rx {
    pub fn new(out: AudioOut, video_tx: Sender<(u32, Codec, Vec<u8>)>) -> Self {
        Rx {
            out,
            video_tx,
            audio: HashMap::new(),
        }
    }

    pub fn on_audio(&mut self, node: u32, seq: u32, data: &[u8]) {
        let rate = self.out.rate.load(Ordering::Relaxed);
        let (dec, rs, rs_rate, last) = self.audio.entry(node).or_insert_with(|| {
            (
                opus::Decoder::new(AUDIO_RATE, opus::Channels::Mono).expect("opus decoder"),
                Resampler::new(AUDIO_RATE, rate),
                rate,
                None,
            )
        });
        if *rs_rate != rate {
            (*rs, *rs_rate) = (Resampler::new(AUDIO_RATE, rate), rate); // speaker was switched
        }
        let mut pcm = vec![0f32; 5760];
        let mut decoded = Vec::new();
        if let Some(l) = *last {
            if seq <= l {
                return; // late or duplicate
            }
            // conceal up to 3 lost 20 ms frames with Opus PLC
            for _ in 0..(seq - l - 1).min(3) {
                if let Ok(n) = dec.decode_float(&[], &mut pcm[..OPUS_FRAME], false) {
                    decoded.extend_from_slice(&pcm[..n]);
                }
            }
        }
        *last = Some(seq);
        if let Ok(n) = dec.decode_float(data, &mut pcm, false) {
            decoded.extend_from_slice(&pcm[..n]);
        }
        let mut out = Vec::with_capacity(decoded.len() * 2);
        rs.process(&decoded, &mut out);
        self.out.push(node, &out);
    }
}

/// Decodes completed frames for every peer (one decoder per sender, replaced when it changes codec)
/// and hands RGB images to the UI.
pub fn video_decode_thread(st: Shared, rx: Receiver<(u32, Codec, Vec<u8>)>) {
    let mut decs: HashMap<u32, (Codec, Box<dyn codec::Decoder>)> = HashMap::new();
    for (node, c, data) in rx {
        if decs.get(&node).is_none_or(|(have, _)| *have != c) {
            match codec::new_decoder(c) {
                Ok(d) => decs.insert(node, (c, d)),
                Err(_) => continue,
            };
        }
        let dec = &mut decs.get_mut(&node).unwrap().1;
        let img = match dec.decode(&data) {
            Ok(Some((w, h, rgb))) => Some(ColorImage::from_rgb([w, h], &rgb)),
            Ok(None) => None,
            Err(_) => {
                // corrupt stream: ask the sender for a fresh keyframe
                if let Some(p) = st.lock().unwrap().peers.get_mut(&node) {
                    p.wait_key = true;
                }
                None
            }
        };
        if let Some(img) = img {
            if let Some(p) = st.lock().unwrap().peers.get_mut(&node) {
                p.video = Some(img);
                p.frames += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_crop_identity_and_aspect() {
        let src: Vec<u8> = (0..4 * 2 * 3).map(|i| i as u8).collect();
        assert_eq!(scale_crop(&src, 4, 2, 4, 2), src);
        // 4:3 source to 16:9 keeps full width, crops rows
        let src = vec![7u8; 640 * 480 * 3];
        assert_eq!(scale_crop(&src, 640, 480, 256, 144).len(), 256 * 144 * 3);
    }

    #[test]
    fn resampler_rates() {
        let mut r = Resampler::new(48_000, 48_000);
        let mut out = Vec::new();
        r.process(&[1.0, 2.0, 3.0], &mut out);
        assert_eq!(out, vec![0.0, 1.0, 2.0]); // one-sample delay, continuous across calls
        r.process(&[4.0], &mut out);
        assert_eq!(out, vec![0.0, 1.0, 2.0, 3.0]);
        let mut r = Resampler::new(44_100, 48_000);
        let mut out = Vec::new();
        r.process(&vec![0.5; 44_100], &mut out);
        assert!((out.len() as i64 - 48_000).abs() <= 1);
    }

    /// Real camera, app closed: `cargo test --release camera_codecs -- --ignored --nocapture`
    /// Captures 2 s of 720p once, then runs every codec over the same frames at the same bitrate and reports
    /// encode speed, bitrate used and picture quality (PSNR of the decoded picture against the camera frame).
    #[test]
    #[ignore]
    fn camera_codecs_720p() {
        let p = &PRESETS[4];
        let mut cam = open_camera(0).expect("camera");
        let frames: Vec<Vec<u8>> = (0..60)
            .map(|_| {
                let img = cam.frame().unwrap().decode_image::<RgbFormat>().unwrap();
                scale_crop(
                    img.as_raw(),
                    img.width() as usize,
                    img.height() as usize,
                    p.w,
                    p.h,
                )
            })
            .collect();
        drop(cam);
        for kbps in [600, 2000] {
            for c in Codec::ALL {
                let mut enc = codec::new_encoder(c, p.w, p.h, p.fps, kbps).unwrap();
                let mut dec = codec::new_decoder(c).unwrap();
                let (mut t_enc, mut bytes, mut sq, mut n) = (0.0, 0usize, 0.0f64, 0usize);
                for rgb in &frames {
                    let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(rgb, (p.w, p.h)));
                    let t0 = Instant::now();
                    let out = enc.encode(&Yuv::from_source(&yuv));
                    t_enc += t0.elapsed().as_secs_f64();
                    let Some((data, _)) = out else { continue };
                    bytes += data.len();
                    if let Ok(Some((_, _, img))) = dec.decode(&data) {
                        sq += img
                            .iter()
                            .zip(rgb)
                            .map(|(a, b)| (*a as f64 - *b as f64).powi(2))
                            .sum::<f64>()
                            / img.len() as f64;
                        n += 1;
                    }
                }
                let psnr = 10.0 * (255.0f64 * 255.0 / (sq / n.max(1) as f64)).log10();
                println!(
                    "{:5} 720p @ {kbps:4} kbps target: encode {:5.1} fps, used {:4.0} kbps, quality {psnr:.1} dB PSNR",
                    c.name(),
                    frames.len() as f64 / t_enc,
                    bytes as f64 * 8.0 / 1000.0 / (frames.len() as f64 / p.fps as f64)
                );
            }
        }
    }

    /// Needs real audio hardware: opens every listed mic and speaker by name, like the dropdowns do.
    #[test]
    #[ignore]
    fn open_every_audio_device() {
        let (tx, rx) = std::sync::mpsc::channel();
        for m in list_devices(true) {
            let r = start_input(Some(&m), tx.clone(), Default::default());
            thread::sleep(Duration::from_millis(300));
            let got: usize = rx.try_iter().map(|c| c.len()).sum();
            println!(
                "mic     {m:45} -> {}",
                match r {
                    Ok(_) => format!("ok, {got} samples in 0.3 s"),
                    Err(e) => e,
                }
            );
        }
        let out = AudioOut::default();
        for s in list_devices(false) {
            let r = start_output(&out, Some(&s));
            println!(
                "speaker {s:45} -> {}",
                match r {
                    Ok(_) => format!("ok @ {} Hz", out.rate.load(Ordering::Relaxed)),
                    Err(e) => e,
                }
            );
        }
        assert!(start_input(Some("no such device"), tx, Default::default()).is_err());
    }

    #[test]
    fn opus_roundtrip() {
        let mut enc =
            opus::Encoder::new(AUDIO_RATE, opus::Channels::Mono, opus::Application::Voip).unwrap();
        let mut buf = [0u8; 1500];
        let n = enc.encode_float(&[0.1; OPUS_FRAME], &mut buf).unwrap();
        let mut dec = opus::Decoder::new(AUDIO_RATE, opus::Channels::Mono).unwrap();
        let mut pcm = [0f32; 5760];
        assert_eq!(
            dec.decode_float(&buf[..n], &mut pcm, false).unwrap(),
            OPUS_FRAME
        );
        assert_eq!(
            dec.decode_float(&[], &mut pcm[..OPUS_FRAME], false)
                .unwrap(),
            OPUS_FRAME
        ); // PLC: buffer size = conceal length
    }
}
