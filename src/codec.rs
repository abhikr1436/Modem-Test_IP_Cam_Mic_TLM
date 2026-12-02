//! Video codecs behind one interface: H.264 (OpenH264) and H.265 (x265 encode + libde265 decode).
//! All are compiled into the exe; nothing is loaded at run time.

use openh264::formats::YUVSource;

/// Codec byte carried in every video packet (Technical Report §4.1). 3 is reserved for AV1.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Codec {
    H264 = 1,
    H265 = 2,
}

impl Codec {
    pub const ALL: [Codec; 2] = [Codec::H264, Codec::H265];
    pub fn from_byte(b: u8) -> Option<Codec> {
        Codec::ALL.into_iter().find(|c| *c as u8 == b)
    }
    pub fn name(self) -> &'static str {
        match self {
            Codec::H264 => "H.264",
            Codec::H265 => "H.265",
        }
    }
}

/// One I420 frame (planar Y, U, V; chroma at half width and height).
pub struct Yuv<'a> {
    pub w: usize,
    pub h: usize,
    pub y: &'a [u8],
    pub u: &'a [u8],
    pub v: &'a [u8],
    pub ys: usize,
    pub cs: usize,
}

impl<'a> Yuv<'a> {
    pub fn from_source(s: &'a impl YUVSource) -> Self {
        let (w, h) = s.dimensions();
        let (ys, us, _) = s.strides();
        Yuv {
            w,
            h,
            y: s.y(),
            u: s.u(),
            v: s.v(),
            ys,
            cs: us,
        }
    }
}

/// BT.601 limited range, the same matrix OpenH264 uses for RGB -> YUV, so colours match across codecs.
#[allow(clippy::too_many_arguments)]
pub fn i420_to_rgb(
    y: &[u8],
    u: &[u8],
    v: &[u8],
    w: usize,
    h: usize,
    ys: usize,
    us: usize,
    vs: usize,
) -> Vec<u8> {
    let mut out = vec![0u8; w * h * 3];
    let clamp = |x: i32| (x >> 8).clamp(0, 255) as u8;
    for row in 0..h {
        for col in 0..w {
            let c = 298 * (y[row * ys + col] as i32 - 16);
            let d = u[(row / 2) * us + col / 2] as i32 - 128;
            let e = v[(row / 2) * vs + col / 2] as i32 - 128;
            let o = (row * w + col) * 3;
            out[o] = clamp(c + 409 * e + 128);
            out[o + 1] = clamp(c - 100 * d - 208 * e + 128);
            out[o + 2] = clamp(c + 516 * d + 128);
        }
    }
    out
}

pub trait Encoder: Send {
    /// Encode one frame; returns the compressed frame and whether it is a keyframe,
    /// or None when the encoder produced nothing for it (rate control skip).
    fn encode(&mut self, f: &Yuv) -> Option<(Vec<u8>, bool)>;
    fn force_key(&mut self);
}

pub trait Decoder: Send {
    /// Decode one compressed frame. Ok(None) = no picture yet; Err = corrupt stream (ask for a keyframe).
    fn decode(&mut self, data: &[u8]) -> Result<Option<(usize, usize, Vec<u8>)>, ()>;
}

pub fn new_encoder(
    c: Codec,
    w: usize,
    h: usize,
    fps: f32,
    kbps: u32,
) -> Result<Box<dyn Encoder>, String> {
    Ok(match c {
        Codec::H264 => Box::new(h264::Enc::new(fps, kbps)?),
        Codec::H265 => Box::new(h265::Enc::new(w, h, fps, kbps)?),
    })
}

pub fn new_decoder(c: Codec) -> Result<Box<dyn Decoder>, String> {
    Ok(match c {
        Codec::H264 => Box::new(h264::Dec::new()?),
        Codec::H265 => Box::new(h265::Dec::new()?),
    })
}

mod h264 {
    use super::*;
    use openh264::OpenH264API;
    use openh264::encoder::{
        BitRate, EncoderConfig, FrameRate, FrameType, IntraFramePeriod, RateControlMode, UsageType,
    };
    use openh264::formats::YUVSlices;

    pub struct Enc(openh264::encoder::Encoder);
    // SAFETY: the OpenH264 encoder is only ever used from the one thread that owns it.
    unsafe impl Send for Enc {}

    impl Enc {
        pub fn new(fps: f32, kbps: u32) -> Result<Self, String> {
            let cfg = EncoderConfig::new()
                .usage_type(UsageType::CameraVideoRealTime)
                .rate_control_mode(RateControlMode::Bitrate)
                .bitrate(BitRate::from_bps(kbps * 1000))
                .max_frame_rate(FrameRate::from_hz(fps))
                .skip_frames(true)
                .intra_frame_period(IntraFramePeriod::from_num_frames((fps * 2.0) as u32));
            openh264::encoder::Encoder::with_api_config(OpenH264API::from_source(), cfg)
                .map(Enc)
                .map_err(|e| e.to_string())
        }
    }

    impl Encoder for Enc {
        fn encode(&mut self, f: &Yuv) -> Option<(Vec<u8>, bool)> {
            let src = YUVSlices::new((f.y, f.u, f.v), (f.w, f.h), (f.ys, f.cs, f.cs));
            let bs = self.0.encode(&src).ok()?;
            let key = matches!(bs.frame_type(), FrameType::IDR | FrameType::I);
            Some((bs.to_vec(), key)).filter(|(d, _)| !d.is_empty())
        }
        fn force_key(&mut self) {
            self.0.force_intra_frame();
        }
    }

    pub struct Dec(openh264::decoder::Decoder);
    // SAFETY: as above, single owner thread.
    unsafe impl Send for Dec {}

    impl Dec {
        pub fn new() -> Result<Self, String> {
            openh264::decoder::Decoder::new()
                .map(Dec)
                .map_err(|e| e.to_string())
        }
    }

    impl Decoder for Dec {
        fn decode(&mut self, data: &[u8]) -> Result<Option<(usize, usize, Vec<u8>)>, ()> {
            match self.0.decode(data) {
                Ok(Some(yuv)) => {
                    let (w, h) = yuv.dimensions();
                    let mut rgb = vec![0u8; w * h * 3];
                    yuv.write_rgb8(&mut rgb);
                    Ok(Some((w, h, rgb)))
                }
                Ok(None) => Ok(None),
                Err(_) => Err(()),
            }
        }
    }
}

/// H.265 through src/h265_shim.c (x265 + libde265, built by build.rs).
mod h265 {
    use super::*;
    use std::ffi::c_void;
    use std::ptr::null;

    unsafe extern "C" {
        fn lw_h265_enc_open(
            w: i32,
            h: i32,
            fps: i32,
            kbps: i32,
            preset: *const std::ffi::c_char,
        ) -> *mut c_void;
        fn lw_h265_enc_encode(
            e: *mut c_void,
            y: *const u8,
            u: *const u8,
            v: *const u8,
            ys: i32,
            cs: i32,
            force_idr: i32,
            out: *mut *const u8,
            len: *mut usize,
            key: *mut i32,
        ) -> i32;
        fn lw_h265_enc_close(e: *mut c_void);
        fn lw_h265_dec_new() -> *mut c_void;
        fn lw_h265_dec_free(d: *mut c_void);
        fn lw_h265_dec_decode(
            d: *mut c_void,
            data: *const u8,
            len: usize,
            y: *mut *const u8,
            u: *mut *const u8,
            v: *mut *const u8,
            ys: *mut i32,
            cs: *mut i32,
            w: *mut i32,
            h: *mut i32,
        ) -> i32;
    }

    /// x265 speed preset used by the app (chosen by `x265_presets` on real camera video).
    pub const PRESET: &str = "ultrafast";

    pub struct Enc {
        e: *mut c_void,
        key: bool,
    }
    // SAFETY: the encoder handle is only used by the one thread that owns this struct.
    unsafe impl Send for Enc {}

    impl Enc {
        pub fn new(w: usize, h: usize, fps: f32, kbps: u32) -> Result<Self, String> {
            Self::with_preset(w, h, fps, kbps, PRESET)
        }

        /// `preset` is an x265 speed preset name ("ultrafast" .. "placebo"), always with tune=zerolatency.
        pub fn with_preset(
            w: usize,
            h: usize,
            fps: f32,
            kbps: u32,
            preset: &str,
        ) -> Result<Self, String> {
            let preset = std::ffi::CString::new(preset).map_err(|e| e.to_string())?;
            // SAFETY: plain ints and a NUL-terminated string in, owned handle (or null) out.
            let e = unsafe {
                lw_h265_enc_open(
                    w as i32,
                    h as i32,
                    fps.round().max(1.0) as i32,
                    kbps as i32,
                    preset.as_ptr(),
                )
            };
            if e.is_null() {
                Err("x265 refused these settings".into())
            } else {
                Ok(Enc { e, key: false })
            }
        }
    }

    impl Drop for Enc {
        fn drop(&mut self) {
            // SAFETY: handle from lw_h265_enc_open, closed once.
            unsafe { lw_h265_enc_close(self.e) };
        }
    }

    impl Encoder for Enc {
        fn encode(&mut self, f: &Yuv) -> Option<(Vec<u8>, bool)> {
            let (mut out, mut len, mut key) = (null(), 0usize, 0i32);
            let force = std::mem::take(&mut self.key) as i32;
            // SAFETY: plane pointers and strides describe `f`, which outlives the call; the output buffer is
            // owned by the shim and copied out before the next call.
            let r = unsafe {
                lw_h265_enc_encode(
                    self.e,
                    f.y.as_ptr(),
                    f.u.as_ptr(),
                    f.v.as_ptr(),
                    f.ys as i32,
                    f.cs as i32,
                    force,
                    &mut out,
                    &mut len,
                    &mut key,
                )
            };
            if r != 1 || out.is_null() || len == 0 {
                return None;
            }
            // SAFETY: the shim returned `len` valid bytes at `out`.
            Some((
                unsafe { std::slice::from_raw_parts(out, len) }.to_vec(),
                key != 0,
            ))
        }
        fn force_key(&mut self) {
            self.key = true;
        }
    }

    pub struct Dec(*mut c_void);
    // SAFETY: the decoder handle is only used by the one decode thread that owns it.
    unsafe impl Send for Dec {}

    impl Dec {
        pub fn new() -> Result<Self, String> {
            // SAFETY: returns an owned handle or null.
            let d = unsafe { lw_h265_dec_new() };
            if d.is_null() {
                Err("libde265 failed to start".into())
            } else {
                Ok(Dec(d))
            }
        }
    }

    impl Drop for Dec {
        fn drop(&mut self) {
            // SAFETY: handle from lw_h265_dec_new, freed once.
            unsafe { lw_h265_dec_free(self.0) };
        }
    }

    impl Decoder for Dec {
        fn decode(&mut self, data: &[u8]) -> Result<Option<(usize, usize, Vec<u8>)>, ()> {
            let (mut y, mut u, mut v) = (null(), null(), null());
            let (mut ys, mut cs, mut w, mut h) = (0, 0, 0, 0);
            // SAFETY: `data` is valid for the call; on success the shim fills plane pointers/strides/size
            // that stay valid until the next call, and we copy them out immediately.
            let r = unsafe {
                lw_h265_dec_decode(
                    self.0,
                    data.as_ptr(),
                    data.len(),
                    &mut y,
                    &mut u,
                    &mut v,
                    &mut ys,
                    &mut cs,
                    &mut w,
                    &mut h,
                )
            };
            match r {
                1 if w > 0 && h > 0 && ys >= w && cs >= (w + 1) / 2 => {
                    let (w, h, ys, cs) = (w as usize, h as usize, ys as usize, cs as usize);
                    let (ch, cw) = (h.div_ceil(2), w.div_ceil(2));
                    // SAFETY: libde265 planes hold at least stride * rows bytes for an 8-bit 4:2:0 picture.
                    let (yp, up, vp) = unsafe {
                        (
                            std::slice::from_raw_parts(y, ys * (h - 1) + w),
                            std::slice::from_raw_parts(u, cs * (ch - 1) + cw),
                            std::slice::from_raw_parts(v, cs * (ch - 1) + cw),
                        )
                    };
                    Ok(Some((w, h, i420_to_rgb(yp, up, vp, w, h, ys, cs, cs))))
                }
                0 => Ok(None),
                _ => Err(()),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::media::{PRESETS, test_pattern};
    use openh264::formats::{RgbSliceU8, YUVBuffer};
    use std::time::Instant;

    /// Encode moving test-pattern frames, decode each one back at once, check size and colour.
    fn roundtrip(c: Codec, preset: usize, frames: u32) {
        let p = &PRESETS[preset];
        let mut enc = new_encoder(c, p.w, p.h, p.fps, p.kbps).unwrap();
        let mut dec = new_decoder(c).unwrap();
        let (mut sent, mut got) = (0, 0);
        for t in 0..frames {
            let rgb = test_pattern(p.w, p.h, t);
            let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(&rgb, (p.w, p.h)));
            if t == 0 {
                enc.force_key();
            }
            if let Some((data, key)) = enc.encode(&Yuv::from_source(&yuv)) {
                assert!(sent > 0 || key, "{c:?}: first frame out must be a keyframe");
                sent += 1;
                // zero latency: the picture for this frame comes out of this call
                let (w, h, out) = dec
                    .decode(&data)
                    .unwrap()
                    .unwrap_or_else(|| panic!("{c:?} frame {t}: no picture"));
                assert_eq!((w, h), (p.w, p.h));
                // compare with the source half a screen away from the moving white sweep; allow codec error
                let x = ((t as usize * 4) % w + w / 2) % w;
                let i = (h / 3 * w + x) * 3;
                let (a, b) = (&out[i..i + 3], &rgb[i..i + 3]);
                assert!(
                    a.iter().zip(b).all(|(p, q)| p.abs_diff(*q) < 48),
                    "{c:?} frame {t}: got {a:?} want {b:?}"
                );
                got += 1;
            }
        }
        assert!(
            got as f64 >= frames as f64 * 0.8,
            "{c:?}: only {got} of {frames} frames decoded"
        );
    }

    #[test]
    fn h264_roundtrip() {
        roundtrip(Codec::H264, 2, 40);
    }

    #[test]
    fn h265_roundtrip() {
        roundtrip(Codec::H265, 2, 40);
    }

    #[test]
    fn h265_forced_keyframe_and_garbage() {
        let p = &PRESETS[0];
        let mut enc = new_encoder(Codec::H265, p.w, p.h, p.fps, p.kbps).unwrap();
        let rgb = test_pattern(p.w, p.h, 0);
        let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(&rgb, (p.w, p.h)));
        for _ in 0..5 {
            enc.encode(&Yuv::from_source(&yuv));
        }
        enc.force_key();
        assert!(
            enc.encode(&Yuv::from_source(&yuv)).unwrap().1,
            "forced frame must be a keyframe"
        );
        // random bytes must give an error or nothing, never a crash
        let mut dec = new_decoder(Codec::H265).unwrap();
        let junk: Vec<u8> = (0..2000u32)
            .map(|i| (i.wrapping_mul(2654435761) >> 13) as u8)
            .collect();
        let _ = dec.decode(&junk);
        let _ = dec.decode(&[0, 0, 0, 1, 0x40, 0x01]);
    }

    /// Real camera, app closed: `cargo test --release x265_presets -- --ignored --nocapture`
    /// Same 2 s of 720p camera video through OpenH264 and each x265 preset at 600 and 1500 kbps.
    #[test]
    #[ignore]
    fn x265_presets() {
        use nokhwa::pixel_format::RgbFormat;
        let p = &PRESETS[4];
        let mut cam = crate::media::open_camera(0).expect("camera");
        let frames: Vec<Vec<u8>> = (0..60)
            .map(|_| {
                let img = cam.frame().unwrap().decode_image::<RgbFormat>().unwrap();
                crate::media::scale_crop(
                    img.as_raw(),
                    img.width() as usize,
                    img.height() as usize,
                    p.w,
                    p.h,
                )
            })
            .collect();
        drop(cam);
        let run = |label: &str, mut enc: Box<dyn Encoder>, mut dec: Box<dyn Decoder>| {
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
            println!(
                "{label:22} encode {:5.1} fps, used {:4.0} kbps, quality {:.2} dB",
                frames.len() as f64 / t_enc,
                bytes as f64 * 8.0 / 1000.0 / (frames.len() as f64 / p.fps as f64),
                10.0 * (255.0f64 * 255.0 / (sq / n.max(1) as f64)).log10()
            );
        };
        for kbps in [600, 1500] {
            run(
                &format!("H.264 @{kbps}"),
                new_encoder(Codec::H264, p.w, p.h, p.fps, kbps).unwrap(),
                new_decoder(Codec::H264).unwrap(),
            );
            for preset in [
                "ultrafast",
                "superfast",
                "veryfast",
                "faster",
                "fast",
                "medium",
            ] {
                let enc = Box::new(h265::Enc::with_preset(p.w, p.h, p.fps, kbps, preset).unwrap());
                run(
                    &format!("H.265 {preset} @{kbps}"),
                    enc,
                    new_decoder(Codec::H265).unwrap(),
                );
            }
        }
    }

    #[test]
    fn codec_byte() {
        for c in Codec::ALL {
            assert_eq!(Codec::from_byte(c as u8), Some(c));
        }
        assert_eq!(Codec::from_byte(0), None);
        assert_eq!(Codec::from_byte(3), None); // AV1: reserved, not built
    }

    /// Encode + decode speed per codec and preset: `cargo test --release codec_speed -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn codec_speed() {
        for c in Codec::ALL {
            for p in PRESETS.iter() {
                let mut enc = new_encoder(c, p.w, p.h, p.fps, p.kbps).unwrap();
                let mut dec = new_decoder(c).unwrap();
                let frames: Vec<_> = (0..90u32)
                    .map(|t| {
                        YUVBuffer::from_rgb8_source(RgbSliceU8::new(
                            &test_pattern(p.w, p.h, t),
                            (p.w, p.h),
                        ))
                    })
                    .collect();
                let (mut te, mut td, mut bytes) = (0.0, 0.0, 0);
                for f in &frames {
                    let t0 = Instant::now();
                    let out = enc.encode(&Yuv::from_source(f));
                    te += t0.elapsed().as_secs_f64();
                    if let Some((d, _)) = out {
                        bytes += d.len();
                        let t1 = Instant::now();
                        let _ = dec.decode(&d);
                        td += t1.elapsed().as_secs_f64();
                    }
                }
                println!(
                    "{:5} {}: encode {:6.1} fps, decode {:6.1} fps (needs {}), {:.0} kbps on test pattern",
                    c.name(),
                    p.name,
                    90.0 / te,
                    90.0 / td,
                    p.fps,
                    bytes as f64 * 8.0 / 1000.0 / (90.0 / p.fps as f64)
                );
            }
        }
    }
}
