//! LW-Mesh RF modem tester: peer discovery, video (H.264), audio (Opus), reliable text, UDP link test + stats.
//! The RF modems act as a transparent Ethernet bridge; every laptop runs the same exe.
//! Each stream can use its own UDP port so the modem can prioritise by port (see docs: Technical Report §2).
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod media;

use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use media::{AudioDevices, CODEC_H264, PRESETS, Rx, VHDR};
use std::collections::{HashMap, HashSet, VecDeque};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};
use std::sync::atomic::Ordering;
use std::sync::mpsc::{self, Sender};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

const MAGIC: &[u8; 4] = b"LWM2"; // v2: beacon carries the receive-port plan
const HDR: usize = 21; // magic 4 | type 1 | node 4 | seq 4 | ts_us 8
const BEACON: u8 = 1;
const TEXT: u8 = 2;
const ACK: u8 = 3;
const PROBE: u8 = 4;
const PING: u8 = 5;
const PONG: u8 = 6;
pub const VIDEO: u8 = 7;
pub const AUDIO: u8 = 8;
const KEYREQ: u8 = 9;
const PTEXT: u8 = 10; // periodic text: own counter, ACKed but never retried, not shown line by line
const PACK: u8 = 11; // ACK for PTEXT (separate from ACK so the two ID spaces never collide)
const PERIOD_MS: std::ops::RangeInclusive<u32> = 5..=60_000;
const MAX_TRIES: u32 = 8;
const STALE: Duration = Duration::from_secs(5);

/// The five traffic classes; each may have its own UDP port.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Stream {
    Ctrl = 0,
    Video = 1,
    Audio = 2,
    Text = 3,
    Test = 4,
}
const STREAMS: [(Stream, &str); 5] = [
    (Stream::Ctrl, "Control (beacon, ping, keyframe req.)"),
    (Stream::Video, "Video"),
    (Stream::Audio, "Audio"),
    (Stream::Text, "Text"),
    (Stream::Test, "Link test"),
];
const DEFAULT_PORTS: [u16; 5] = [5004, 5006, 5008, 5010, 5012];

/// Receive (listen) ports and default destination ports, per stream.
#[derive(Clone, PartialEq, Debug)]
pub struct Ports {
    single: bool,
    rx: [u16; 5],
    tx: [u16; 5],
}

impl Ports {
    fn rx(&self, s: Stream) -> u16 {
        if self.single {
            self.rx[0]
        } else {
            self.rx[s as usize]
        }
    }
    fn tx(&self, s: Stream) -> u16 {
        if self.single {
            self.tx[0]
        } else {
            self.tx[s as usize]
        }
    }
    fn rx_all(&self) -> [u16; 5] {
        STREAMS.map(|(s, _)| self.rx(s))
    }
}

pub fn now_us() -> u64 {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    EPOCH.get_or_init(Instant::now).elapsed().as_micros() as u64
}

pub fn encode(kind: u8, node: u32, seq: u32, ts: u64, body: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(HDR + body.len());
    b.extend_from_slice(MAGIC);
    b.push(kind);
    b.extend_from_slice(&node.to_le_bytes());
    b.extend_from_slice(&seq.to_le_bytes());
    b.extend_from_slice(&ts.to_le_bytes());
    b.extend_from_slice(body);
    b
}

/// Returns (kind, node, seq, ts, body). Anything malformed is dropped: this is a trust boundary.
fn decode(b: &[u8]) -> Option<(u8, u32, u32, u64, &[u8])> {
    if b.len() < HDR || &b[..4] != MAGIC {
        return None;
    }
    Some((
        b[4],
        u32::from_le_bytes(b[5..9].try_into().ok()?),
        u32::from_le_bytes(b[9..13].try_into().ok()?),
        u64::from_le_bytes(b[13..21].try_into().ok()?),
        &b[HDR..],
    ))
}

fn beacon_body(ports: &Ports, name: &str) -> Vec<u8> {
    let mut b: Vec<u8> = ports
        .rx_all()
        .iter()
        .flat_map(|p| p.to_le_bytes())
        .collect();
    b.extend_from_slice(name.as_bytes());
    b
}

fn parse_beacon(body: &[u8]) -> Option<([u16; 5], String)> {
    if body.len() < 10 {
        return None;
    }
    let ports = std::array::from_fn(|i| u16::from_le_bytes([body[2 * i], body[2 * i + 1]]));
    Some((ports, String::from_utf8_lossy(&body[10..]).into_owned()))
}

/// Link-test counters for one sender -> me. Reset whenever the sender starts a new run.
#[derive(Default)]
struct Probe {
    run: u32,
    first_seq: i64,
    max_seq: i64,
    rx_pkts: u64,
    rx_bytes: u64,
    reordered: u64,
    jitter_us: f64,
    last_transit: Option<i64>,
    win_seq: i64,
    win_pkts: u64,
    win_bytes: u64,
}

impl Probe {
    fn on_probe(&mut self, run: u32, seq: u32, ts: u64, len: usize, now: u64) {
        let seq = seq as i64;
        if run != self.run || self.rx_pkts == 0 {
            *self = Probe {
                run,
                first_seq: seq,
                max_seq: seq - 1,
                win_seq: seq - 1,
                ..Default::default()
            };
        }
        if seq > self.max_seq {
            self.max_seq = seq;
        } else {
            self.reordered += 1;
        }
        // RFC 3550 jitter: clock offset between laptops cancels out
        let transit = now as i64 - ts as i64;
        if let Some(prev) = self.last_transit {
            self.jitter_us += ((transit - prev).abs() as f64 - self.jitter_us) / 16.0;
        }
        self.last_transit = Some(transit);
        self.rx_pkts += 1;
        self.rx_bytes += len as u64;
    }

    fn total_loss_pct(&self) -> f64 {
        let expected = (self.max_seq - self.first_seq + 1).max(0) as f64;
        if expected == 0.0 {
            0.0
        } else {
            (1.0 - self.rx_pkts as f64 / expected).max(0.0) * 100.0
        }
    }

    /// Roll the 1-second window; returns (kbps, loss %).
    fn tick(&mut self) -> (f64, f64) {
        let kbps = (self.rx_bytes - self.win_bytes) as f64 * 8.0 / 1000.0;
        let expected = (self.max_seq - self.win_seq).max(0) as f64;
        let got = (self.rx_pkts - self.win_pkts) as f64;
        let loss = if expected == 0.0 {
            0.0
        } else {
            (1.0 - got / expected).max(0.0) * 100.0
        };
        self.win_seq = self.max_seq;
        self.win_pkts = self.rx_pkts;
        self.win_bytes = self.rx_bytes;
        (kbps, loss)
    }
}

#[derive(Default)]
pub struct Peer {
    name: String,
    ip: Option<IpAddr>,
    ports: Option<[u16; 5]>, // receive ports it advertised in its beacon
    last_seen: Option<Instant>,
    rtt_ms: f64,
    probe: Probe,
    kbps: f64,
    loss_pct: f64,
    hist_kbps: VecDeque<[f64; 2]>,
    hist_loss: VecDeque<[f64; 2]>,
    // media rates (peer -> me)
    vbytes: u64,
    abytes: u64,
    win_v: u64,
    win_a: u64,
    win_frames: u64,
    v_kbps: f64,
    a_kbps: f64,
    fps: f64,
    vlost: u64,
    // video frame reassembly
    asm_started: bool,
    asm_done: bool,
    asm_id: u32,
    asm_key: bool,
    asm_got: usize,
    asm_parts: Vec<Option<Vec<u8>>>,
    pub wait_key: bool,
    last_keyreq: Option<Instant>,
    pub video: Option<ColorImage>,
    pub frames: u64,
    ptext: PeriodicRx,
}

/// What arrived of a peer's periodic text (peer -> me).
#[derive(Default)]
struct PeriodicRx {
    rx: u64,
    first: i64,
    max: i64,
    text: String,
    last_at: Option<Instant>,
    interval_ms: f64, // smoothed arrival interval
}

impl PeriodicRx {
    fn on_msg(&mut self, seq: u32, text: &[u8], now: Instant) {
        let seq = seq as i64;
        if self.rx == 0 || seq + 1000 < self.max {
            // first message, or the sender's counter restarted
            *self = PeriodicRx {
                first: seq,
                max: seq - 1,
                ..Default::default()
            };
        }
        self.max = self.max.max(seq);
        self.rx += 1;
        if let Some(t) = self.last_at {
            let iv = now.duration_since(t).as_secs_f64() * 1000.0;
            self.interval_ms = if self.rx == 2 {
                iv
            } else {
                self.interval_ms + (iv - self.interval_ms) / 8.0
            };
        }
        self.last_at = Some(now);
        self.text = String::from_utf8_lossy(text).into_owned();
    }

    fn loss_pct(&self) -> f64 {
        let expected = (self.max - self.first + 1).max(1) as f64;
        (1.0 - self.rx as f64 / expected).max(0.0) * 100.0
    }
}

impl Peer {
    fn label(&self, id: u32) -> String {
        match (&self.name, self.ip) {
            (n, _) if !n.is_empty() => n.clone(),
            (_, Some(ip)) => ip.to_string(),
            _ => format!("{id:08x}"),
        }
    }

    fn alive(&self) -> bool {
        self.last_seen.is_some_and(|t| t.elapsed() < STALE)
    }

    fn tick(&mut self, t: f64) {
        (self.kbps, self.loss_pct) = self.probe.tick();
        self.v_kbps = (self.vbytes - self.win_v) as f64 * 8.0 / 1000.0;
        self.a_kbps = (self.abytes - self.win_a) as f64 * 8.0 / 1000.0;
        self.fps = (self.frames - self.win_frames) as f64;
        (self.win_v, self.win_a, self.win_frames) = (self.vbytes, self.abytes, self.frames);
        for (h, v) in [
            (&mut self.hist_kbps, self.kbps),
            (&mut self.hist_loss, self.loss_pct),
        ] {
            h.push_back([t, v]);
            if h.len() > 120 {
                h.pop_front();
            }
        }
    }

    /// Collect fragments of one encoded frame; hand complete frames to the decoder.
    /// After any loss, frames are dropped until the next keyframe so the picture never smears.
    fn on_video(&mut self, node: u32, fid: u32, body: &[u8], tx: &Sender<(u32, Vec<u8>)>) {
        if body.len() < VHDR || body[0] != CODEC_H264 {
            return;
        }
        let key = body[1] != 0;
        let idx = u16::from_le_bytes([body[2], body[3]]) as usize;
        let cnt = u16::from_le_bytes([body[4], body[5]]) as usize;
        if cnt == 0 || idx >= cnt {
            return;
        }
        if !self.asm_started || fid != self.asm_id {
            if self.asm_started {
                let ahead = fid.wrapping_sub(self.asm_id);
                if ahead > u32::MAX / 2 {
                    return; // late fragment of a frame we already gave up on
                }
                let lost = (ahead - 1) as u64 + !self.asm_done as u64;
                if lost > 0 {
                    self.vlost += lost;
                    self.wait_key = true;
                }
            } else {
                self.wait_key = true; // first frame we see must be a keyframe
            }
            self.asm_started = true;
            self.asm_done = false;
            self.asm_id = fid;
            self.asm_key = key;
            self.asm_got = 0;
            self.asm_parts = vec![None; cnt];
        }
        if self.asm_done || cnt != self.asm_parts.len() || self.asm_parts[idx].is_some() {
            return;
        }
        self.asm_parts[idx] = Some(body[VHDR..].to_vec());
        self.asm_got += 1;
        if self.asm_got < cnt {
            return;
        }
        self.asm_done = true;
        if self.wait_key && !self.asm_key {
            return;
        }
        self.wait_key = false;
        let frame: Vec<u8> = self.asm_parts.iter().flatten().flatten().copied().collect();
        let _ = tx.send((node, frame));
    }
}

/// One row of the routing matrix: which streams go to this IP.
#[derive(Clone, Debug, PartialEq)]
pub struct Dest {
    ip: IpAddr,
    on: [bool; 5], // indexed by Stream; Ctrl is unused (beacons always go to every row)
    auto: bool,    // added by discovery: skipped while its peer is silent
}

struct Chat {
    from: String,
    text: String,
    delivered: usize,
    targets: usize,
}

struct Pending {
    buf: Vec<u8>,
    to: SocketAddr,
    tries: u32,
    last: Instant,
    chat: usize,
}

pub struct State {
    me: u32,
    name: String,
    // network
    bind_ip: String,
    bound_ip: Option<Ipv4Addr>,
    bcast: String,
    ports: Ports,
    socks: HashMap<u16, Arc<UdpSocket>>, // keyed by local port
    net_status: String,
    dests: Vec<Dest>,
    auto_add: bool,
    loopback: bool,
    pub peers: HashMap<u32, Peer>,
    // text
    chat: Vec<Chat>,
    pending: HashMap<(u32, IpAddr), Pending>, // (message id, destination)
    seen: HashSet<(u32, u32)>,                // (node, message id) already shown
    next_seq: u32,
    // link test
    running: bool,
    run_id: u32,
    size: usize,
    rate_kbps: u32,
    tx_kbps: f64,
    // media
    pub cameras: Vec<String>,
    pub cam_pref: String,
    pub cam_on: bool,
    pub cam_idx: u32,
    pub cam_status: String,
    pub preset: usize,
    pub video_kbps: u32,
    pub send_video: bool,
    pub send_audio: bool,
    pub force_key: bool,
    pub preview: Option<ColorImage>,
    pub tx_vbytes: u64,
    pub tx_abytes: u64,
    tx_vkbps: f64,
    tx_akbps: f64,
    // periodic text (sender side)
    p_on: bool,
    p_period_ms: u32,
    p_text: String,
    p_seq: u32,
    p_sent: u64,
    p_acked: u64,
    p_rtt_ms: f64,
    p_inflight: HashMap<(u32, IpAddr), Instant>,
}

impl State {
    fn new() -> Self {
        let me = std::process::id()
            ^ std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .subsec_nanos();
        State {
            me,
            name: std::env::var("COMPUTERNAME").unwrap_or_else(|_| "laptop".into()),
            bind_ip: "0.0.0.0".into(),
            bound_ip: None,
            bcast: "192.168.10.255".into(),
            ports: Ports {
                single: true,
                rx: DEFAULT_PORTS,
                tx: DEFAULT_PORTS,
            },
            socks: HashMap::new(),
            net_status: String::new(),
            dests: vec![],
            auto_add: true,
            loopback: false,
            peers: HashMap::new(),
            chat: vec![],
            pending: HashMap::new(),
            seen: HashSet::new(),
            next_seq: 0,
            running: false,
            run_id: 0,
            size: 1200,
            rate_kbps: 1000,
            tx_kbps: 0.0,
            cameras: vec![],
            cam_pref: String::new(),
            cam_on: false,
            cam_idx: 0,
            cam_status: "Camera off".into(),
            preset: 2,
            video_kbps: PRESETS[2].kbps,
            send_video: false,
            send_audio: false,
            force_key: false,
            preview: None,
            tx_vbytes: 0,
            tx_abytes: 0,
            tx_vkbps: 0.0,
            tx_akbps: 0.0,
            p_on: false,
            p_period_ms: 140,
            p_text: String::new(),
            p_seq: 0,
            p_sent: 0,
            p_acked: 0,
            p_rtt_ms: 0.0,
            p_inflight: HashMap::new(),
        }
    }

    /// The socket a stream is sent from (source port = that stream's receive port).
    fn sock(&self, s: Stream) -> Option<Arc<UdpSocket>> {
        self.socks.get(&self.ports.rx(s)).cloned()
    }

    /// Port to reach `ip` on for stream `s`: what it advertised, else our destination-port plan.
    fn port_for(&self, ip: IpAddr, s: Stream) -> u16 {
        self.peers
            .values()
            .find(|p| p.ip == Some(ip) && p.ports.is_some())
            .and_then(|p| p.ports)
            .map_or(self.ports.tx(s), |pp| pp[s as usize])
    }

    /// Socket + destinations for one stream, from the routing matrix.
    pub fn route(&self, s: Stream) -> (Option<Arc<UdpSocket>>, Vec<SocketAddr>) {
        let alive = |ip: IpAddr| self.peers.values().any(|p| p.ip == Some(ip) && p.alive());
        let targets = self
            .dests
            .iter()
            .filter(|d| d.on[s as usize] && (!d.auto || alive(d.ip)))
            .map(|d| SocketAddr::new(d.ip, self.port_for(d.ip, s)))
            .collect();
        (self.sock(s), targets)
    }

    fn add_dest(&mut self, ip: IpAddr, auto: bool) {
        if !self.dests.iter().any(|d| d.ip == ip) {
            self.dests.push(Dest {
                ip,
                on: [true; 5],
                auto,
            });
        }
    }

    fn set_loopback(&mut self, on: bool) {
        self.loopback = on;
        let lo = IpAddr::V4(Ipv4Addr::LOCALHOST);
        if on {
            self.add_dest(lo, false);
        } else {
            self.dests.retain(|d| d.ip != lo);
            self.peers.remove(&self.me);
        }
    }
}

pub type Shared = Arc<Mutex<State>>;
type SharedRx = Arc<Mutex<Rx>>;

fn on_packet(st: &mut State, rx: &mut Rx, sock: &UdpSocket, buf: &[u8], from: SocketAddr) {
    let Some((kind, node, seq, ts, body)) = decode(buf) else {
        return;
    };
    // our own broadcasts come back to us; only loopback-test traffic (127.0.0.1) counts as a peer
    if node == st.me && !from.ip().is_loopback() {
        return;
    }
    let now = now_us();
    if kind == BEACON && st.auto_add {
        st.add_dest(from.ip(), true);
    }
    let p = st.peers.entry(node).or_default();
    p.ip = Some(from.ip());
    p.last_seen = Some(Instant::now());
    match kind {
        BEACON => {
            if let Some((ports, name)) = parse_beacon(body) {
                (p.ports, p.name) = (Some(ports), name);
            }
        }
        PROBE if body.len() >= 4 => p.probe.on_probe(
            u32::from_le_bytes(body[..4].try_into().unwrap()),
            seq,
            ts,
            buf.len(),
            now,
        ),
        VIDEO => {
            p.vbytes += buf.len() as u64;
            p.on_video(node, seq, body, &rx.video_tx);
        }
        AUDIO => {
            p.abytes += buf.len() as u64;
            rx.on_audio(node, seq, body);
        }
        KEYREQ => st.force_key = true,
        // replies go back to the exact address+port they came from, on the socket they arrived on
        PING => {
            let _ = sock.send_to(&encode(PONG, st.me, seq, ts, &[]), from);
        }
        PONG => p.rtt_ms = now.saturating_sub(ts) as f64 / 1000.0,
        TEXT => {
            let _ = sock.send_to(&encode(ACK, st.me, seq, 0, &[]), from);
            if st.seen.insert((node, seq)) {
                let from_name = p.label(node);
                st.chat.push(Chat {
                    from: from_name,
                    text: String::from_utf8_lossy(body).into_owned(),
                    delivered: 0,
                    targets: 0,
                });
            }
        }
        ACK => {
            if let Some(pd) = st.pending.remove(&(seq, from.ip())) {
                st.chat[pd.chat].delivered += 1;
            }
        }
        PTEXT => {
            let _ = sock.send_to(&encode(PACK, st.me, seq, 0, &[]), from);
            p.ptext.on_msg(seq, body, Instant::now());
        }
        PACK => {
            if let Some(t) = st.p_inflight.remove(&(seq, from.ip())) {
                st.p_acked += 1;
                let rtt = t.elapsed().as_secs_f64() * 1000.0;
                st.p_rtt_ms = if st.p_acked == 1 {
                    rtt
                } else {
                    st.p_rtt_ms + (rtt - st.p_rtt_ms) / 8.0
                };
            }
        }
        _ => {}
    }
}

fn bind(ip: Ipv4Addr, port: u16) -> std::io::Result<UdpSocket> {
    use socket2::{Domain, Protocol, Socket, Type};
    let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    // big buffers so a 720p keyframe burst (~40 packets) isn't dropped by Windows' 64 KB default
    let _ = s.set_recv_buffer_size(4 << 20);
    let _ = s.set_send_buffer_size(4 << 20);
    s.set_broadcast(true)?;
    // lets the receiver notice when its socket was closed by apply_net
    s.set_read_timeout(Some(Duration::from_millis(250)))?;
    s.bind(&SocketAddr::from((ip, port)).into())?;
    Ok(s.into())
}

fn spawn_receiver(st: Shared, rx: SharedRx, port: u16, sock: Arc<UdpSocket>) {
    thread::spawn(move || {
        let mut buf = [0u8; 65536];
        loop {
            // errors (timeout, Windows 10054 "port unreachable" echoes) just loop
            let r = sock.recv_from(&mut buf);
            let mut s = st.lock().unwrap();
            if !s.socks.get(&port).is_some_and(|x| Arc::ptr_eq(x, &sock)) {
                return; // replaced or closed: dropping our Arc frees the port
            }
            if let Ok((n, from)) = r {
                on_packet(&mut s, &mut rx.lock().unwrap(), &sock, &buf[..n], from);
            }
        }
    });
}

/// (Re)open sockets so exactly the ports in the plan are bound. Unchanged ports keep their socket.
fn apply_net(st: Shared, rx: SharedRx) {
    let (bind_ip, mut want) = {
        let s = st.lock().unwrap();
        (s.bind_ip.trim().to_string(), s.ports.rx_all().to_vec())
    };
    want.sort();
    want.dedup();
    let Ok(ip) = bind_ip.parse::<Ipv4Addr>() else {
        st.lock().unwrap().net_status = format!("Bind IP '{bind_ip}' is not a valid IPv4 address");
        return;
    };
    {
        let mut s = st.lock().unwrap();
        let ip_changed = s.bound_ip != Some(ip);
        s.socks.retain(|p, _| !ip_changed && want.contains(p));
        s.bound_ip = Some(ip);
    }
    let mut errs = vec![];
    for &port in &want {
        if st.lock().unwrap().socks.contains_key(&port) {
            continue;
        }
        // a socket we just closed stays bound until its receiver wakes (≤250 ms)
        let mut res = bind(ip, port);
        for _ in 0..10 {
            if res.is_ok() {
                break;
            }
            thread::sleep(Duration::from_millis(100));
            res = bind(ip, port);
        }
        match res {
            Ok(sock) => {
                let sock = Arc::new(sock);
                st.lock().unwrap().socks.insert(port, sock.clone());
                spawn_receiver(st.clone(), rx.clone(), port, sock);
            }
            Err(e) => errs.push(format!("UDP {port}: {e}")),
        }
    }
    let list = want
        .iter()
        .map(u16::to_string)
        .collect::<Vec<_>>()
        .join(", ");
    st.lock().unwrap().net_status = if errs.is_empty() {
        format!("Listening on {ip}, UDP {list}")
    } else {
        format!("Could not open {} (another copy running?)", errs.join("; "))
    };
}

fn spawn_workers(st: Shared) {
    // ticker: beacons, pings, keyframe requests, text retries, per-second stats
    {
        let st = st.clone();
        thread::spawn(move || {
            let start = Instant::now();
            let mut last_sec = Instant::now() - Duration::from_secs(2);
            loop {
                thread::sleep(Duration::from_millis(100));
                let mut s = st.lock().unwrap();
                let s = &mut *s;
                if let Some(sock) = s.sock(Stream::Text) {
                    for pd in s
                        .pending
                        .values_mut()
                        .filter(|p| p.last.elapsed() > Duration::from_millis(500))
                    {
                        let _ = sock.send_to(&pd.buf, pd.to);
                        pd.tries += 1;
                        pd.last = Instant::now();
                    }
                }
                s.pending.retain(|_, p| p.tries < MAX_TRIES);
                // a periodic message not ACKed within 5 s counts as lost
                s.p_inflight
                    .retain(|_, t| t.elapsed() < Duration::from_secs(5));
                let Some(ctrl) = s.sock(Stream::Ctrl) else {
                    continue;
                };
                let keyreq = encode(KEYREQ, s.me, 0, 0, &[]);
                let wants_key: Vec<(u32, IpAddr)> = s
                    .peers
                    .iter()
                    .filter(|(_, p)| {
                        p.wait_key
                            && p.last_keyreq
                                .is_none_or(|t| t.elapsed() > Duration::from_millis(700))
                    })
                    .filter_map(|(id, p)| Some((*id, p.ip?)))
                    .collect();
                for (id, ip) in wants_key {
                    let _ =
                        ctrl.send_to(&keyreq, SocketAddr::new(ip, s.port_for(ip, Stream::Ctrl)));
                    s.peers.get_mut(&id).unwrap().last_keyreq = Some(Instant::now());
                }
                if last_sec.elapsed() < Duration::from_secs(1) {
                    continue;
                }
                let secs = last_sec.elapsed().as_secs_f64().min(2.0);
                last_sec = Instant::now();
                s.tx_vkbps = std::mem::take(&mut s.tx_vbytes) as f64 * 8.0 / 1000.0 / secs;
                s.tx_akbps = std::mem::take(&mut s.tx_abytes) as f64 * 8.0 / 1000.0 / secs;
                let beacon = encode(BEACON, s.me, 0, 0, &beacon_body(&s.ports, &s.name));
                let _ = ctrl.send_to(&beacon, (s.bcast.trim(), s.ports.tx(Stream::Ctrl)));
                for d in &s.dests {
                    let _ = ctrl.send_to(
                        &beacon,
                        SocketAddr::new(d.ip, s.port_for(d.ip, Stream::Ctrl)),
                    );
                }
                let ping = encode(PING, s.me, 0, now_us(), &[]);
                let pings: Vec<SocketAddr> = s
                    .peers
                    .values()
                    .filter_map(|p| Some(SocketAddr::new(p.ip?, s.port_for(p.ip?, Stream::Ctrl))))
                    .collect();
                for a in pings {
                    let _ = ctrl.send_to(&ping, a);
                }
                let t = start.elapsed().as_secs_f64();
                for p in s.peers.values_mut() {
                    p.tick(t);
                }
            }
        });
    }
    // periodic text sender: one message per period, missed slots skipped (never bursts to catch up)
    {
        let st = st.clone();
        thread::spawn(move || {
            let (mut start, mut slot) = (None::<Instant>, 0u64);
            loop {
                thread::sleep(Duration::from_millis(1));
                let mut s = st.lock().unwrap();
                let (sock, targets) = s.route(Stream::Text);
                let Some(sock) =
                    sock.filter(|_| s.p_on && !s.p_text.is_empty() && !targets.is_empty())
                else {
                    start = None;
                    continue;
                };
                let t0 = *start.get_or_insert_with(|| {
                    slot = 0;
                    Instant::now()
                });
                let due = t0.elapsed().as_millis() as u64 / s.p_period_ms.max(1) as u64 + 1; // first one at once
                if due <= slot {
                    continue;
                }
                slot = due;
                let seq = s.p_seq;
                s.p_seq = s.p_seq.wrapping_add(1);
                let pkt = encode(PTEXT, s.me, seq, now_us(), s.p_text.as_bytes());
                for to in targets {
                    if sock.send_to(&pkt, to).is_ok() {
                        s.p_sent += 1;
                        s.p_inflight.insert((seq, to.ip()), Instant::now());
                    }
                }
            }
        });
    }
    // link-test sender, paced by "packets owed since start" so OS sleep granularity can't skew the rate
    thread::spawn(move || {
        let (mut seq, mut sent, mut start) = (0u32, 0u64, None::<Instant>);
        let (mut sec_bytes, mut sec_start) = (0u64, Instant::now());
        loop {
            thread::sleep(Duration::from_millis(1));
            let (running, me, run, (sock, targets), size, rate) = {
                let s = st.lock().unwrap();
                (
                    s.running,
                    s.me,
                    s.run_id,
                    s.route(Stream::Test),
                    s.size,
                    s.rate_kbps,
                )
            };
            let Some(sock) = sock.filter(|_| running && !targets.is_empty()) else {
                start = None;
                st.lock().unwrap().tx_kbps = 0.0;
                thread::sleep(Duration::from_millis(50));
                continue;
            };
            let t0 = *start.get_or_insert_with(|| {
                seq = 0;
                sent = 0;
                Instant::now()
            });
            let due =
                (t0.elapsed().as_secs_f64() * rate as f64 * 1000.0 / 8.0 / size as f64) as u64;
            let owed = due.saturating_sub(sent);
            let mut body = vec![0u8; size - HDR];
            body[..4].copy_from_slice(&run.to_le_bytes());
            for _ in 0..owed.min(50) {
                let pkt = encode(PROBE, me, seq, now_us(), &body);
                for a in &targets {
                    if sock.send_to(&pkt, a).is_ok() {
                        sec_bytes += pkt.len() as u64;
                    }
                }
                seq += 1;
            }
            sent = due; // if we fell >50 behind, skip ahead instead of bursting
            if sec_start.elapsed() >= Duration::from_secs(1) {
                st.lock().unwrap().tx_kbps =
                    sec_bytes as f64 * 8.0 / 1000.0 / sec_start.elapsed().as_secs_f64();
                sec_bytes = 0;
                sec_start = Instant::now();
            }
        }
    });
}

// ---------- settings file (key=value lines next to the exe) ----------

fn cfg_path() -> std::path::PathBuf {
    std::env::current_exe()
        .map(|p| p.with_extension("cfg"))
        .unwrap_or_else(|_| "LW-Mesh-Tester.cfg".into())
}

fn ports_str(p: &[u16; 5]) -> String {
    p.map(|x| x.to_string()).join(",")
}

fn parse_ports(v: &str) -> Option<[u16; 5]> {
    let v: Vec<u16> = v
        .split(',')
        .map(|x| x.trim().parse().ok())
        .collect::<Option<_>>()?;
    v.try_into().ok()
}

fn config_text(s: &State, a: &AudioDevices) -> String {
    let mut out = format!(
        "name={}\nbind_ip={}\nbroadcast={}\nsingle_port={}\nrx_ports={}\ntx_ports={}\nauto_add={}\ncamera={}\npreset={}\nvideo_kbps={}\nmic={}\nspeaker={}\n",
        s.name,
        s.bind_ip,
        s.bcast,
        s.ports.single as u8,
        ports_str(&s.ports.rx),
        ports_str(&s.ports.tx),
        s.auto_add as u8,
        s.cameras
            .get(s.cam_idx as usize)
            .cloned()
            .unwrap_or_default(),
        s.preset,
        s.video_kbps,
        a.mic_sel.clone().unwrap_or_default(),
        a.spk_sel.clone().unwrap_or_default(),
    );
    out += &format!("text_period_ms={}\n", s.p_period_ms);
    // hand-added rows only: discovered ones come back by themselves; loopback is per session
    for d in s.dests.iter().filter(|d| !d.auto && !d.ip.is_loopback()) {
        let f = |i: Stream| d.on[i as usize] as u8;
        out += &format!(
            "dest={},{},{},{},{}\n",
            d.ip,
            f(Stream::Video),
            f(Stream::Audio),
            f(Stream::Text),
            f(Stream::Test)
        );
    }
    out
}

/// Applies a settings file to `s`; returns the saved (mic, speaker). Bad lines are ignored.
fn apply_config(s: &mut State, text: &str) -> (Option<String>, Option<String>) {
    let (mut mic, mut spk) = (None, None);
    let flag = |v: &str| v.trim() == "1";
    let opt = |v: &str| Some(v.to_string()).filter(|v| !v.is_empty());
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        match k.trim() {
            "name" if !v.is_empty() => s.name = v.into(),
            "bind_ip" => s.bind_ip = v.trim().into(),
            "broadcast" => s.bcast = v.trim().into(),
            "single_port" => s.ports.single = flag(v),
            "rx_ports" => s.ports.rx = parse_ports(v).unwrap_or(s.ports.rx),
            "tx_ports" => s.ports.tx = parse_ports(v).unwrap_or(s.ports.tx),
            "auto_add" => s.auto_add = flag(v),
            "camera" => s.cam_pref = v.into(),
            "preset" => {
                s.preset = v
                    .trim()
                    .parse()
                    .ok()
                    .filter(|p| *p < PRESETS.len())
                    .unwrap_or(s.preset)
            }
            "video_kbps" => {
                s.video_kbps = v
                    .trim()
                    .parse()
                    .ok()
                    .filter(|k| (50..=4000).contains(k))
                    .unwrap_or(s.video_kbps)
            }
            "text_period_ms" => {
                s.p_period_ms = v
                    .trim()
                    .parse()
                    .ok()
                    .filter(|p| PERIOD_MS.contains(p))
                    .unwrap_or(s.p_period_ms)
            }
            "mic" => mic = opt(v),
            "speaker" => spk = opt(v),
            "dest" => {
                let f: Vec<&str> = v.split(',').map(str::trim).collect();
                if let (Some(Ok(ip)), 5) = (f.first().map(|x| x.parse::<Ipv4Addr>()), f.len()) {
                    let on = |i: usize| f.get(i) == Some(&"1");
                    s.dests.push(Dest {
                        ip: IpAddr::V4(ip),
                        on: [true, on(1), on(2), on(3), on(4)],
                        auto: false,
                    });
                }
            }
            _ => {}
        }
    }
    (mic, spk)
}

// ---------- UI ----------

#[derive(PartialEq)]
enum Tab {
    Video,
    Link,
    Network,
}

struct App {
    st: Shared,
    rx: SharedRx,
    audio: AudioDevices,
    input: String,
    new_dest: String,
    ports_edit: Ports,
    bind_edit: String,
    tab: Tab,
    textures: HashMap<u32, TextureHandle>,
    preview_tex: Option<TextureHandle>,
}

impl App {
    fn send_text(&mut self) {
        let text = std::mem::take(&mut self.input);
        if text.trim().is_empty() {
            return;
        }
        let mut s = self.st.lock().unwrap();
        let s = &mut *s;
        let seq = s.next_seq;
        s.next_seq += 1;
        let buf = encode(TEXT, s.me, seq, now_us(), text.as_bytes());
        let idx = s.chat.len();
        let (sock, targets) = s.route(Stream::Text);
        s.chat.push(Chat {
            from: "me".into(),
            text,
            delivered: 0,
            targets: targets.len(),
        });
        let Some(sock) = sock else { return };
        for to in targets {
            let _ = sock.send_to(&buf, to);
            s.pending.insert(
                (seq, to.ip()),
                Pending {
                    buf: buf.clone(),
                    to,
                    tries: 1,
                    last: Instant::now(),
                    chat: idx,
                },
            );
        }
    }

    fn save_settings(&self) {
        let text = config_text(&self.st.lock().unwrap(), &self.audio);
        let _ = std::fs::write(cfg_path(), text);
    }

    fn apply_network(&mut self) {
        {
            let mut s = self.st.lock().unwrap();
            s.ports = self.ports_edit.clone();
            s.bind_ip = self.bind_edit.clone();
            s.net_status = "Applying…".into();
        }
        let (st, rx) = (self.st.clone(), self.rx.clone());
        thread::spawn(move || apply_net(st, rx));
        self.save_settings();
    }
}

/// Dropdown of audio devices; `None` = Windows default. Returns true when the choice changed.
fn device_combo(
    ui: &mut egui::Ui,
    label: &str,
    devices: &[String],
    sel: &mut Option<String>,
) -> bool {
    let before = sel.clone();
    egui::ComboBox::from_label(label)
        .selected_text(sel.as_deref().unwrap_or("Windows default"))
        .width(170.0)
        .show_ui(ui, |ui| {
            ui.selectable_value(sel, None, "Windows default");
            for d in devices {
                ui.selectable_value(sel, Some(d.clone()), d);
            }
        });
    *sel != before
}

fn set_texture(ctx: &egui::Context, slot: &mut Option<TextureHandle>, name: &str, img: ColorImage) {
    match slot {
        Some(t) => t.set(img, TextureOptions::LINEAR),
        None => *slot = Some(ctx.load_texture(name, img, TextureOptions::LINEAR)),
    }
}

impl eframe::App for App {
    fn on_exit(&mut self) {
        self.save_settings();
    }

    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        ui.ctx().request_repaint_after(Duration::from_millis(33));
        let st = self.st.clone();
        let ctx = ui.ctx().clone();

        // move freshly decoded frames into GPU textures
        {
            let mut s = st.lock().unwrap();
            if let Some(img) = s.preview.take() {
                set_texture(&ctx, &mut self.preview_tex, "preview", img);
            }
            for (id, p) in s.peers.iter_mut() {
                if let Some(img) = p.video.take() {
                    let mut slot = self.textures.remove(id);
                    set_texture(&ctx, &mut slot, &format!("peer{id}"), img);
                    self.textures.insert(*id, slot.unwrap());
                }
            }
        }

        egui::Panel::top("top").show(ui, |ui| {
            let mut s = st.lock().unwrap();
            ui.horizontal(|ui| {
                ui.strong(format!("{}  (node {:08x})", s.name, s.me));
                ui.separator();
                let bad = !s.net_status.starts_with("Listening");
                let col = if bad { egui::Color32::LIGHT_RED } else { ui.visuals().weak_text_color() };
                ui.colored_label(col, &s.net_status);
                ui.separator();
                let mut lb = s.loopback;
                if ui
                    .checkbox(&mut lb, "Loopback test")
                    .on_hover_text("Adds 127.0.0.1 as a destination for every stream, to test the full encode → UDP → decode path on one laptop. Use headphones or mute to avoid audio feedback.")
                    .changed()
                {
                    s.set_loopback(lb);
                }
            });
        });

        egui::Panel::left("media").min_size(270.0).show(ui, |ui| {
            let mut s = st.lock().unwrap();
            let s = &mut *s;
            ui.heading("Media");
            let cam_name = s
                .cameras
                .get(s.cam_idx as usize)
                .cloned()
                .unwrap_or_else(|| "(searching…)".into());
            egui::ComboBox::from_label("Camera")
                .selected_text(cam_name)
                .width(170.0)
                .show_ui(ui, |ui| {
                    for (i, c) in s.cameras.iter().enumerate() {
                        ui.selectable_value(&mut s.cam_idx, i as u32, c);
                    }
                });
            ui.checkbox(&mut s.cam_on, "Camera on");
            ui.small(&s.cam_status);
            let before = s.preset;
            egui::ComboBox::from_label("Quality")
                .selected_text(PRESETS[s.preset].name)
                .show_ui(ui, |ui| {
                    for (i, p) in PRESETS.iter().enumerate() {
                        ui.selectable_value(
                            &mut s.preset,
                            i,
                            format!("{}  {}x{} @{}fps", p.name, p.w, p.h, p.fps),
                        );
                    }
                });
            if s.preset != before {
                s.video_kbps = PRESETS[s.preset].kbps;
            }
            ui.add(
                egui::Slider::new(&mut s.video_kbps, 50..=4000)
                    .logarithmic(true)
                    .text("video kbps"),
            );
            egui::ComboBox::from_label("Codec")
                .selected_text("H.264")
                .show_ui(ui, |ui| {
                    let _ = ui.selectable_label(true, "H.264");
                    ui.add_enabled(false, egui::Button::new("H.265 (not built in)"));
                });
            ui.checkbox(&mut s.send_video, "Send video");
            ui.checkbox(&mut s.send_audio, "Send audio (Opus 24 kbps)");
            let a = &mut self.audio;
            if device_combo(ui, "Mic", &a.mics, &mut a.mic_sel) {
                a.open_mic();
            }
            if device_combo(ui, "Speaker", &a.spks, &mut a.spk_sel) {
                a.open_spk();
            }
            if ui.small_button("Refresh device lists").clicked() {
                a.refresh();
            }
            let mut mute = a.out.mute.load(Ordering::Relaxed);
            if ui.checkbox(&mut mute, "Mute speakers").changed() {
                a.out.mute.store(mute, Ordering::Relaxed);
            }
            let level = f32::from_bits(a.level.load(Ordering::Relaxed)).min(1.0);
            ui.add(
                egui::ProgressBar::new(level)
                    .desired_width(230.0)
                    .text("mic level"),
            );
            for err in [&a.mic_err, &a.spk_err] {
                if !err.is_empty() {
                    ui.colored_label(egui::Color32::LIGHT_RED, err);
                }
            }
            ui.label(format!(
                "TX video {:.0} kbps   audio {:.0} kbps",
                s.tx_vkbps, s.tx_akbps
            ));
            ui.small("(TX counts every copy: video to 3 destinations = 3x)");
            ui.separator();
            ui.label("Local preview");
            if let Some(t) = &self.preview_tex {
                ui.add(egui::Image::new(t).max_size(egui::vec2(250.0, 141.0)));
            }
        });

        egui::Panel::right("chat").min_size(280.0).show(ui, |ui| {
            ui.heading("Text");
            ui.small("Goes to destinations with 'Text' ticked (Network tab).");
            let send = ui
                .horizontal(|ui| {
                    let r =
                        ui.add(egui::TextEdit::singleline(&mut self.input).desired_width(200.0));
                    let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    ui.button("Send").clicked() || enter
                })
                .inner;
            if send {
                self.send_text();
            }
            {
                let mut s = st.lock().unwrap();
                let s = &mut *s;
                ui.horizontal(|ui| {
                    ui.checkbox(&mut s.p_on, "Send periodically, every")
                        .on_hover_text("Sends the text in the box above again and again at this period. Each copy is ACKed but never retried.");
                    ui.add(egui::DragValue::new(&mut s.p_period_ms).range(PERIOD_MS).suffix(" ms").speed(1));
                });
                if s.p_on {
                    s.p_text = self.input.clone(); // follows the box live
                    if self.input.is_empty() {
                        ui.colored_label(egui::Color32::LIGHT_RED, "Type a message above to start");
                    }
                }
                let pct = if s.p_sent == 0 { 0.0 } else { s.p_acked as f64 * 100.0 / s.p_sent as f64 };
                ui.small(format!(
                    "sent {} · ACKed {} ({pct:.1} %) · ACK RTT {:.1} ms",
                    s.p_sent, s.p_acked, s.p_rtt_ms
                ));
                if ui.small_button("Reset counters").clicked() {
                    (s.p_sent, s.p_acked, s.p_rtt_ms) = (0, 0, 0.0);
                    s.p_inflight.clear();
                    for p in s.peers.values_mut() {
                        p.ptext = PeriodicRx::default();
                    }
                }
                let mut ids: Vec<u32> = s.peers.iter().filter(|(_, p)| p.ptext.rx > 0).map(|(id, _)| *id).collect();
                ids.sort();
                for id in ids {
                    let p = &s.peers[&id];
                    let r = &p.ptext;
                    ui.small(format!(
                        "From {}: {} received · loss {:.1} % · every {:.1} ms · \"{}\"",
                        p.label(id),
                        r.rx,
                        r.loss_pct(),
                        r.interval_ms,
                        r.text
                    ));
                }
                ui.separator();
            }
            egui::ScrollArea::vertical()
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    let s = st.lock().unwrap();
                    for c in &s.chat {
                        let status = if c.from == "me" {
                            format!("  [{}/{} delivered]", c.delivered, c.targets)
                        } else {
                            String::new()
                        };
                        ui.label(format!("{}: {}{}", c.from, c.text, status));
                    }
                });
        });

        egui::CentralPanel::default().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.selectable_value(
                    &mut self.tab,
                    Tab::Video,
                    egui::RichText::new("Video").heading(),
                );
                ui.selectable_value(
                    &mut self.tab,
                    Tab::Link,
                    egui::RichText::new("Link test & stats").heading(),
                );
                ui.selectable_value(
                    &mut self.tab,
                    Tab::Network,
                    egui::RichText::new("Network").heading(),
                );
            });
            ui.separator();
            match self.tab {
                Tab::Video => video_tab(ui, &st.lock().unwrap(), &self.textures),
                Tab::Link => link_tab(ui, &mut st.lock().unwrap()),
                Tab::Network => {
                    if network_tab(
                        ui,
                        &mut st.lock().unwrap(),
                        &mut self.ports_edit,
                        &mut self.bind_edit,
                        &mut self.new_dest,
                    ) {
                        self.apply_network();
                    }
                }
            }
        });
    }
}

fn video_tab(ui: &mut egui::Ui, s: &State, textures: &HashMap<u32, TextureHandle>) {
    let mut ids: Vec<u32> = s
        .peers
        .keys()
        .copied()
        .filter(|id| textures.contains_key(id))
        .collect();
    ids.sort();
    if ids.is_empty() {
        ui.label("No incoming video yet. On the other laptop: Camera on + Send video, and make sure this laptop's IP has 'Video' ticked in its Network tab.");
        ui.label("With only one laptop: tick 'Loopback test' in the top bar to watch your own stream come back through the network path.");
        return;
    }
    let cols = (ids.len() as f32).sqrt().ceil() as usize;
    let tile_w = (ui.available_width() / cols as f32 - 12.0).max(160.0);
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("tiles").spacing([8.0, 8.0]).show(ui, |ui| {
            for (i, id) in ids.iter().enumerate() {
                let p = &s.peers[id];
                ui.vertical(|ui| {
                    ui.add(egui::Image::new(&textures[id]).max_size(egui::vec2(tile_w, tile_w * 9.0 / 16.0)));
                    ui.label(format!(
                        "{}   {:.0} fps  video {:.0} kbps  audio {:.0} kbps  lost frames {}  RTT {:.0} ms",
                        p.label(*id),
                        p.fps,
                        p.v_kbps,
                        p.a_kbps,
                        p.vlost,
                        p.rtt_ms
                    ));
                });
                if (i + 1) % cols == 0 {
                    ui.end_row();
                }
            }
        });
    });
}

fn link_tab(ui: &mut egui::Ui, s: &mut State) {
    ui.label("All stats are for traffic from that peer → this laptop.");
    egui::Grid::new("peers").striped(true).show(ui, |ui| {
        for h in [
            "Name",
            "IP",
            "Seen",
            "RTT ms",
            "Video kbps",
            "FPS",
            "Lost frames",
            "Audio kbps",
            "Test kbps",
            "Loss % 1s",
            "Loss % run",
            "Jitter ms",
            "Reordered",
        ] {
            ui.strong(h);
        }
        ui.end_row();
        let mut ids: Vec<_> = s.peers.keys().copied().collect();
        ids.sort();
        for id in ids {
            let p = &s.peers[&id];
            let ago = p
                .last_seen
                .map_or(f64::INFINITY, |t| t.elapsed().as_secs_f64());
            let col = |t: String| {
                if p.alive() {
                    egui::RichText::new(t)
                } else {
                    egui::RichText::new(t).weak()
                }
            };
            for cell in [
                p.label(id),
                p.ip.map_or("-".into(), |a| a.to_string()),
                format!("{ago:.0}s ago"),
                format!("{:.1}", p.rtt_ms),
                format!("{:.0}", p.v_kbps),
                format!("{:.0}", p.fps),
                p.vlost.to_string(),
                format!("{:.0}", p.a_kbps),
                format!("{:.0}", p.kbps),
                format!("{:.1}", p.loss_pct),
                format!("{:.1}", p.probe.total_loss_pct()),
                format!("{:.2}", p.probe.jitter_us / 1000.0),
                p.probe.reordered.to_string(),
            ] {
                ui.label(col(cell));
            }
            ui.end_row();
        }
    });

    ui.separator();
    ui.heading("Link test (dummy UDP packets)");
    ui.horizontal(|ui| {
        ui.add(egui::Slider::new(&mut s.size, 64..=1400).text("packet bytes"));
        ui.add(
            egui::Slider::new(&mut s.rate_kbps, 50..=12000)
                .logarithmic(true)
                .text("kbps per destination"),
        );
        if ui
            .button(if s.running { "Stop" } else { "Start" })
            .clicked()
        {
            s.running = !s.running;
            if s.running {
                s.run_id = s.run_id.wrapping_add(1);
            }
        }
        ui.label(format!("actual tx: {:.0} kbps", s.tx_kbps));
    });
    ui.small("Goes to destinations with 'Link test' ticked (Network tab). Rates count the UDP payload only (IP+UDP headers add 28 bytes per packet). Raise the rate until loss appears to find the modem's real capacity. Stop video first for a clean measurement.");

    let half = (ui.available_height() / 2.0 - 14.0).max(100.0);
    for (title, kbps) in [
        ("Test traffic received, kbps", true),
        ("Test traffic loss % (per second)", false),
    ] {
        ui.label(title);
        Plot::new(title)
            .height(half)
            .legend(Legend::default())
            .show(ui, |pui| {
                for (id, p) in &s.peers {
                    let h = if kbps { &p.hist_kbps } else { &p.hist_loss };
                    pui.line(Line::new(
                        p.label(*id),
                        PlotPoints::from(h.iter().copied().collect::<Vec<_>>()),
                    ));
                }
            });
    }
}

/// Returns true when the user pressed Apply for the bind IP / port plan.
fn network_tab(
    ui: &mut egui::Ui,
    s: &mut State,
    ports: &mut Ports,
    bind: &mut String,
    new_dest: &mut String,
) -> bool {
    let mut apply = false;
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.heading("This laptop");
        egui::Grid::new("me").num_columns(2).show(ui, |ui| {
            ui.label("Name");
            ui.text_edit_singleline(&mut s.name);
            ui.end_row();
            ui.label("Bind IP");
            ui.text_edit_singleline(bind)
                .on_hover_text("Local address to receive on. 0.0.0.0 = all interfaces; set the modem-side Ethernet IP to keep traffic off Wi-Fi.");
            ui.end_row();
            ui.label("Broadcast address");
            ui.text_edit_singleline(&mut s.bcast)
                .on_hover_text("Where discovery beacons are sent, e.g. 192.168.10.255 for a 192.168.10.x /24 network.");
            ui.end_row();
        });

        ui.add_space(8.0);
        ui.heading("Ports");
        ui.checkbox(&mut ports.single, "Same port for all streams");
        ui.small("Separate ports let the RF modem prioritise by port, e.g. audio above video above link test.");
        egui::Grid::new("ports").striped(true).show(ui, |ui| {
            ui.strong("Stream");
            ui.strong("Receive on (local)");
            ui.strong("Send to (remote default)");
            ui.end_row();
            let rows: &[(Stream, &str)] = if ports.single { &[(Stream::Ctrl, "All streams")] } else { &STREAMS };
            for (st, name) in rows {
                let i = *st as usize;
                ui.label(*name);
                ui.add(egui::DragValue::new(&mut ports.rx[i]).range(1..=65535));
                ui.add(egui::DragValue::new(&mut ports.tx[i]).range(1..=65535));
                ui.end_row();
            }
        });
        ui.small("'Send to' is used only for destinations that have not announced their own ports (one-way link or broadcast blocked). Peers that send beacons are reached on the ports they announce.");
        ui.horizontal(|ui| {
            let changed = *ports != s.ports || *bind != s.bind_ip;
            if ui.add_enabled(changed, egui::Button::new("Apply")).clicked() {
                apply = true;
            }
            if ui.button("Reset to defaults").clicked() {
                *ports = Ports { single: ports.single, rx: DEFAULT_PORTS, tx: DEFAULT_PORTS };
            }
            ui.label(&s.net_status);
        });

        ui.add_space(8.0);
        ui.heading("Destinations");
        ui.checkbox(&mut s.auto_add, "Auto-add discovered peers (all streams ticked)");
        let lo = IpAddr::V4(Ipv4Addr::LOCALHOST);
        let mut remove = None;
        egui::Grid::new("dests").striped(true).show(ui, |ui| {
            for h in ["IP", "Peer", "Video", "Audio", "Text", "Link test", "Ports used (ctrl/video/audio/text/test)", ""] {
                ui.strong(h);
            }
            ui.end_row();
            for (i, d) in s.dests.iter_mut().enumerate() {
                ui.label(d.ip.to_string());
                let peer = s.peers.values().find(|p| p.ip == Some(d.ip));
                let status = match peer {
                    Some(p) if p.alive() => p.name.clone(),
                    Some(_) => "silent".into(),
                    None if d.auto => "discovered".into(),
                    None => "not heard yet".into(),
                };
                ui.label(if d.auto { format!("{status} (auto)") } else { status });
                for st in [Stream::Video, Stream::Audio, Stream::Text, Stream::Test] {
                    ui.checkbox(&mut d.on[st as usize], "");
                }
                let used: [u16; 5] = peer.and_then(|p| p.ports).unwrap_or(STREAMS.map(|(st, _)| s.ports.tx(st)));
                ui.label(used.map(|p| p.to_string()).join(" / "));
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
                ui.end_row();
            }
        });
        if let Some(i) = remove {
            if s.dests[i].ip == lo {
                s.set_loopback(false);
            } else {
                s.dests.remove(i);
            }
        }
        ui.horizontal(|ui| {
            ui.label("Add IP:");
            ui.add(egui::TextEdit::singleline(new_dest).desired_width(130.0).hint_text("192.168.10.2"));
            let ip = new_dest.trim().parse::<Ipv4Addr>().ok();
            if ui.add_enabled(ip.is_some(), egui::Button::new("Add destination")).clicked() {
                s.add_dest(IpAddr::V4(ip.unwrap()), false);
                new_dest.clear();
            }
            if !new_dest.trim().is_empty() && ip.is_none() {
                ui.colored_label(egui::Color32::LIGHT_RED, "not an IPv4 address");
            }
        });
        ui.small("Each ticked box sends one copy of that stream to that IP (unicast). Discovered rows are skipped while their peer is silent; hand-added rows are always sent to.");
    });
    apply
}

fn main() -> eframe::Result {
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1400.0, 820.0]),
        ..Default::default()
    };
    let mut state = State::new();
    let (mic_sel, spk_sel) = match std::fs::read_to_string(cfg_path()) {
        Ok(text) => apply_config(&mut state, &text),
        Err(_) => (None, None),
    };
    let (ports_edit, bind_edit) = (state.ports.clone(), state.bind_ip.clone());
    let st = Arc::new(Mutex::new(state));

    let (mic_tx, mic_rx) = mpsc::channel();
    let audio = AudioDevices::new(mic_tx, mic_sel, spk_sel);
    let (video_tx, video_rx) = mpsc::channel();
    let rx: SharedRx = Arc::new(Mutex::new(Rx::new(audio.out.clone(), video_tx)));

    apply_net(st.clone(), rx.clone());
    spawn_workers(st.clone());
    {
        let st = st.clone();
        thread::spawn(move || media::audio_send_thread(st, mic_rx));
    }
    {
        let st = st.clone();
        thread::spawn(move || media::camera_thread(st));
    }
    {
        let st = st.clone();
        thread::spawn(move || media::video_decode_thread(st, video_rx));
    }

    eframe::run_native(
        "LW-Mesh Tester",
        opts,
        Box::new(move |_| {
            Ok(Box::new(App {
                st,
                rx,
                audio,
                input: String::new(),
                new_dest: String::new(),
                ports_edit,
                bind_edit,
                tab: Tab::Video,
                textures: HashMap::new(),
                preview_tex: None,
            }))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codec_roundtrip_and_rejects_garbage() {
        let b = encode(PROBE, 7, 42, 999, b"hi");
        assert_eq!(decode(&b), Some((PROBE, 7, 42, 999, &b"hi"[..])));
        assert_eq!(decode(b"junk"), None);
        assert_eq!(decode(&b[..HDR - 1]), None);
        let mut old = b.clone();
        old[3] = b'1'; // v1 packet
        assert_eq!(decode(&old), None);
    }

    #[test]
    fn documented_text_packet_bytes() {
        // the worked example in the Technical Report §4.2
        let b = encode(TEXT, 0x1c8ea024, 3, 3_200_000, b"hi");
        let hex: Vec<String> = b.iter().map(|x| format!("{x:02X}")).collect();
        assert_eq!(
            hex.join(" "),
            "4C 57 4D 32 02 24 A0 8E 1C 03 00 00 00 00 D4 30 00 00 00 00 00 68 69"
        );
    }

    #[test]
    fn beacon_ports_roundtrip() {
        let p = Ports {
            single: false,
            rx: [1, 2, 3, 4, 5],
            tx: DEFAULT_PORTS,
        };
        assert_eq!(
            parse_beacon(&beacon_body(&p, "LAPTOP-A")),
            Some(([1, 2, 3, 4, 5], "LAPTOP-A".into()))
        );
        let single = Ports { single: true, ..p };
        assert_eq!(parse_beacon(&beacon_body(&single, "")).unwrap().0, [1; 5]);
        assert_eq!(parse_beacon(&[1, 2, 3]), None);
    }

    #[test]
    fn routing_matrix_and_port_choice() {
        let mut s = State::new();
        s.ports = Ports {
            single: false,
            rx: DEFAULT_PORTS,
            tx: [6000, 6001, 6002, 6003, 6004],
        };
        let a: IpAddr = "10.0.0.2".parse().unwrap();
        let b: IpAddr = "10.0.0.3".parse().unwrap();
        s.dests.push(Dest {
            ip: a,
            on: [true, true, false, true, false],
            auto: false,
        });
        s.dests.push(Dest {
            ip: b,
            on: [true; 5],
            auto: true,
        }); // auto + never heard -> skipped
        // a has announced its ports; b has not
        s.peers.insert(
            1,
            Peer {
                ip: Some(a),
                ports: Some([7000, 7001, 7002, 7003, 7004]),
                last_seen: Some(Instant::now()),
                ..Default::default()
            },
        );
        assert_eq!(s.route(Stream::Video).1, vec![SocketAddr::new(a, 7001)]);
        assert!(s.route(Stream::Audio).1.is_empty());
        s.dests[1].auto = false; // hand-added: always sent, on the remote-default port
        assert_eq!(s.route(Stream::Audio).1, vec![SocketAddr::new(b, 6002)]);
        s.ports.single = true;
        s.peers.clear();
        assert_eq!(
            s.route(Stream::Text).1,
            vec![SocketAddr::new(a, 6000), SocketAddr::new(b, 6000)]
        );
    }

    #[test]
    fn config_roundtrip_and_bad_lines() {
        let mut s = State::new();
        s.ports = Ports {
            single: false,
            rx: [5100, 5101, 5102, 5103, 5104],
            tx: [5200, 5201, 5202, 5203, 5204],
        };
        s.bind_ip = "192.168.10.1".into();
        s.dests.push(Dest {
            ip: "192.168.10.2".parse().unwrap(),
            on: [true, true, false, true, false],
            auto: false,
        });
        s.dests.push(Dest {
            ip: "192.168.10.9".parse().unwrap(),
            on: [true; 5],
            auto: true,
        }); // not saved
        let (tx, _rx) = mpsc::channel();
        let text = config_text(&s, &AudioDevices::new(tx, Some("Mic X".into()), None));
        let mut t = State::new();
        let (mic, spk) = apply_config(
            &mut t,
            &format!("{text}garbage\nrx_ports=1,2\npreset=99\ndest=not-an-ip,1,1,1,1\n"),
        );
        assert_eq!(
            (t.ports.clone(), t.bind_ip.clone()),
            (s.ports.clone(), s.bind_ip.clone())
        );
        assert_eq!(t.dests, vec![s.dests[0].clone()]);
        assert_eq!((mic.as_deref(), spk), (Some("Mic X"), None));
        assert_eq!(t.preset, 2); // out of range ignored
    }

    #[test]
    fn periodic_text_counts_loss_interval_and_restart() {
        let mut r = PeriodicRx::default();
        let t = Instant::now();
        for (i, seq) in [10u32, 11, 13, 14].iter().enumerate() {
            r.on_msg(*seq, b"ping", t + Duration::from_millis(20 * i as u64)); // seq 12 lost
        }
        assert_eq!(r.rx, 4);
        assert!((r.loss_pct() - 20.0).abs() < 1e-9); // 4 of 5
        assert!((r.interval_ms - 20.0).abs() < 1e-6);
        assert_eq!(r.text, "ping");
        r.on_msg(5000, b"x", t + Duration::from_secs(1));
        r.on_msg(0, b"new", t + Duration::from_secs(2)); // big backward jump = counter restarted
        assert_eq!((r.rx, r.loss_pct()), (1, 0.0));
        let mut s = State::new();
        assert_eq!(apply_config(&mut s, "text_period_ms=20\n").0, None);
        assert_eq!(s.p_period_ms, 20);
        apply_config(&mut s, "text_period_ms=1\n"); // below 5 ms: ignored
        assert_eq!(s.p_period_ms, 20);
    }

    #[test]
    fn probe_loss_reorder_and_new_run() {
        let mut p = Probe::default();
        for seq in [0, 1, 3, 2, 5] {
            p.on_probe(1, seq, 0, 100, 0); // 4 missing, 2 late
        }
        assert_eq!(p.rx_pkts, 5);
        assert_eq!(p.reordered, 1);
        assert!((p.total_loss_pct() - 100.0 / 6.0).abs() < 1e-9);
        let (kbps, loss) = p.tick();
        assert!((loss - 100.0 / 6.0).abs() < 1e-9);
        assert!((kbps - 4.0).abs() < 1e-9); // 500 bytes in 1 s
        p.on_probe(2, 0, 0, 100, 0); // restart resets counters
        assert_eq!((p.rx_pkts, p.reordered), (1, 0));
    }

    fn frag(key: bool, idx: u16, cnt: u16, data: &[u8]) -> Vec<u8> {
        let mut b = vec![CODEC_H264, key as u8];
        b.extend_from_slice(&idx.to_le_bytes());
        b.extend_from_slice(&cnt.to_le_bytes());
        b.extend_from_slice(data);
        b
    }

    #[test]
    fn video_reassembly_waits_for_keyframe_after_loss() {
        let (tx, rx) = mpsc::channel();
        let mut p = Peer::default();
        // frame 0: keyframe in two fragments, delivered out of order
        p.on_video(1, 0, &frag(true, 1, 2, b"cd"), &tx);
        p.on_video(1, 0, &frag(true, 0, 2, b"ab"), &tx);
        p.on_video(1, 0, &frag(true, 0, 2, b"ab"), &tx); // duplicate ignored
        assert_eq!(rx.try_recv().unwrap(), (1, b"abcd".to_vec()));
        // frame 1 loses a fragment, frame 2 (P-frame) must be dropped, frame 3 (key) delivered
        p.on_video(1, 1, &frag(false, 0, 2, b"x"), &tx);
        p.on_video(1, 2, &frag(false, 0, 1, b"p"), &tx);
        assert!(p.wait_key && rx.try_recv().is_err());
        assert_eq!(p.vlost, 1);
        p.on_video(1, 3, &frag(true, 0, 1, b"k"), &tx);
        assert_eq!(rx.try_recv().unwrap(), (1, b"k".to_vec()));
        assert!(!p.wait_key);
        // garbage never panics
        p.on_video(1, 4, &[CODEC_H264, 0, 5, 0, 1, 0], &tx);
        p.on_video(1, 4, &[9, 9], &tx);
    }
}
