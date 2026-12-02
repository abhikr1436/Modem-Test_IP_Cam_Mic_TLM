//! LW-Mesh RF modem tester: video (H.264), audio (Opus), reliable + periodic text, UDP link test + stats.
//! The laptop hands exactly ONE copy of each packet to its own RF modem; the modem delivers it over RF.
//! Each stream has its own send-to address (default: the subnet broadcast) and may use its own UDP port
//! so the modem can prioritise by port (see docs: Technical Report §2).
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod codec;
mod media;

use codec::Codec;
use eframe::egui::{self, ColorImage, TextureHandle, TextureOptions};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use media::{AudioDevices, PRESETS, Rx, VHDR};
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
const ACK_WINDOW: Duration = Duration::from_secs(5);
const STALE: Duration = Duration::from_secs(5);
const DEFAULT_TO: Ipv4Addr = Ipv4Addr::new(192, 168, 10, 255);

/// The five traffic classes; each may have its own UDP port and send-to address.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Stream {
    Ctrl = 0,
    Video = 1,
    Audio = 2,
    Text = 3,
    Test = 4,
}
const STREAMS: [(Stream, &str); 5] = [
    (Stream::Ctrl, "Control (beacon, ping)"),
    (Stream::Video, "Video"),
    (Stream::Audio, "Audio"),
    (Stream::Text, "Text"),
    (Stream::Test, "Link test"),
];
const DEFAULT_PORTS: [u16; 5] = [5004, 5006, 5008, 5010, 5012];

/// Per stream: local receive port, and the ONE address + port its packets are sent to.
#[derive(Clone, PartialEq, Debug)]
pub struct Ports {
    single: bool,
    rx: [u16; 5],
    tx: [u16; 5],
    to: [Ipv4Addr; 5],
}

impl Ports {
    fn default_plan() -> Self {
        Ports {
            single: true,
            rx: DEFAULT_PORTS,
            tx: DEFAULT_PORTS,
            to: [DEFAULT_TO; 5],
        }
    }
    fn i(&self, s: Stream) -> usize {
        if self.single { 0 } else { s as usize }
    }
    fn rx(&self, s: Stream) -> u16 {
        self.rx[self.i(s)]
    }
    fn tx(&self, s: Stream) -> u16 {
        self.tx[self.i(s)]
    }
    fn to(&self, s: Stream) -> Ipv4Addr {
        self.to[self.i(s)]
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
    vcodec: Option<Codec>, // codec of the video this peer sends
    ptext: PeriodicRx,
    // my periodic text as acknowledged by this peer
    p_acked: u64,
    p_rtt_ms: f64,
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
    fn on_video(&mut self, node: u32, fid: u32, body: &[u8], tx: &Sender<(u32, Codec, Vec<u8>)>) {
        if body.len() < VHDR {
            return;
        }
        let Some(codec) = Codec::from_byte(body[0]) else {
            return;
        }; // unknown codec: drop
        if self.vcodec != Some(codec) {
            // sender switched codec: start over and wait for its first keyframe
            self.vcodec = Some(codec);
            self.asm_started = false;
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
        let _ = tx.send((node, codec, frame));
    }
}

struct Chat {
    from: String,
    text: String,
    delivered: usize,
    targets: usize,
}

/// A sent text message: re-sent (one copy) until every expected laptop has ACKed, or MAX_TRIES.
struct Pending {
    buf: Vec<u8>,
    to: SocketAddr,
    tries: u32,
    last: Instant,
    born: Instant,
    chat: usize,
    expect: HashSet<IpAddr>,
    acked: HashSet<IpAddr>,
}

pub struct State {
    me: u32,
    name: String,
    // network
    bind_ip: String,
    bound_ip: Option<Ipv4Addr>,
    ports: Ports,
    socks: HashMap<u16, Arc<UdpSocket>>, // keyed by local port
    net_status: String,
    loopback: bool,
    pub peers: HashMap<u32, Peer>,
    // text
    chat: Vec<Chat>,
    pending: HashMap<u32, Pending>, // by message id
    seen: HashSet<(u32, u32)>,      // (node, message id) already shown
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
    pub codec: Codec,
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
    p_inflight: HashMap<u32, Instant>, // message id -> send time, kept for ACK_WINDOW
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
            ports: Ports::default_plan(),
            socks: HashMap::new(),
            net_status: String::new(),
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
            codec: Codec::H264,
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
            p_inflight: HashMap::new(),
        }
    }

    /// The socket a stream is sent from (source port = that stream's receive port).
    fn sock(&self, s: Stream) -> Option<Arc<UdpSocket>> {
        self.socks.get(&self.ports.rx(s)).cloned()
    }

    /// The one address a stream goes to. Loopback test sends it back to this laptop instead.
    fn dest(&self, s: Stream) -> SocketAddr {
        if self.loopback {
            SocketAddr::from((Ipv4Addr::LOCALHOST, self.ports.rx(s)))
        } else {
            SocketAddr::from((self.ports.to(s), self.ports.tx(s)))
        }
    }

    /// Socket + its single destination for one stream (a Vec so callers can loop uniformly).
    pub fn route(&self, s: Stream) -> (Option<Arc<UdpSocket>>, Vec<SocketAddr>) {
        (self.sock(s), vec![self.dest(s)])
    }

    /// Unicast reply port for a peer (keyframe request): what it advertised, else our plan.
    fn port_for(&self, ip: IpAddr, s: Stream) -> u16 {
        self.peers
            .values()
            .find(|p| p.ip == Some(ip) && p.ports.is_some())
            .and_then(|p| p.ports)
            .map_or(self.ports.tx(s), |pp| pp[s as usize])
    }

    /// Which laptops should ACK a text sent to `to`: that one laptop if it is a known peer's IP,
    /// otherwise (broadcast, or an address nobody announced) every peer heard recently.
    fn text_expect(&self, to: SocketAddr) -> HashSet<IpAddr> {
        let alive: HashSet<IpAddr> = self
            .peers
            .values()
            .filter(|p| p.alive())
            .filter_map(|p| p.ip)
            .collect();
        if alive.contains(&to.ip()) {
            HashSet::from([to.ip()])
        } else {
            alive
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
            if let Some(pd) = st.pending.get_mut(&seq) {
                if pd.acked.insert(from.ip()) {
                    st.chat[pd.chat].delivered += 1;
                }
            }
        }
        PTEXT => {
            let _ = sock.send_to(&encode(PACK, st.me, seq, 0, &[]), from);
            p.ptext.on_msg(seq, body, Instant::now());
        }
        PACK => {
            if let Some(t) = st.p_inflight.get(&seq) {
                let rtt = t.elapsed().as_secs_f64() * 1000.0;
                p.p_acked += 1;
                p.p_rtt_ms = if p.p_acked == 1 {
                    rtt
                } else {
                    p.p_rtt_ms + (rtt - p.p_rtt_ms) / 8.0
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
    // ticker: text retries, keyframe requests; every second beacon, ping, stats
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
                    for pd in s.pending.values_mut() {
                        let missing = !pd.expect.is_subset(&pd.acked);
                        if missing
                            && pd.tries < MAX_TRIES
                            && pd.last.elapsed() > Duration::from_millis(500)
                        {
                            let _ = sock.send_to(&pd.buf, pd.to); // still one copy
                            pd.tries += 1;
                            pd.last = Instant::now();
                        }
                    }
                }
                // keep a message a while after its last send so late ACKs still count
                s.pending.retain(|_, p| p.born.elapsed() < ACK_WINDOW);
                s.p_inflight.retain(|_, t| t.elapsed() < ACK_WINDOW);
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
                    // a reply to one sender, so unicast to it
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
                // one beacon and one ping per second; every laptop that hears the ping answers
                let to = s.dest(Stream::Ctrl);
                let _ = ctrl.send_to(
                    &encode(BEACON, s.me, 0, 0, &beacon_body(&s.ports, &s.name)),
                    to,
                );
                let _ = ctrl.send_to(&encode(PING, s.me, 0, now_us(), &[]), to);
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
                let (sock, to) = (s.sock(Stream::Text), s.dest(Stream::Text));
                let Some(sock) = sock.filter(|_| s.p_on && !s.p_text.is_empty()) else {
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
                if sock
                    .send_to(&encode(PTEXT, s.me, seq, now_us(), s.p_text.as_bytes()), to)
                    .is_ok()
                {
                    s.p_sent += 1;
                    s.p_inflight.insert(seq, Instant::now());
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
            let (running, me, run, sock, to, size, rate) = {
                let s = st.lock().unwrap();
                (
                    s.running,
                    s.me,
                    s.run_id,
                    s.sock(Stream::Test),
                    s.dest(Stream::Test),
                    s.size,
                    s.rate_kbps,
                )
            };
            let Some(sock) = sock.filter(|_| running) else {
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
                if sock.send_to(&pkt, to).is_ok() {
                    sec_bytes += pkt.len() as u64;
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

fn join<T: ToString>(v: &[T]) -> String {
    v.iter().map(T::to_string).collect::<Vec<_>>().join(",")
}

fn parse5<T: std::str::FromStr>(v: &str) -> Option<[T; 5]> {
    let v: Vec<T> = v
        .split(',')
        .map(|x| x.trim().parse().ok())
        .collect::<Option<_>>()?;
    v.try_into().ok()
}

fn config_text(s: &State, a: &AudioDevices) -> String {
    format!(
        "name={}\nbind_ip={}\nsingle_port={}\nrx_ports={}\ntx_ports={}\nsend_to={}\ncamera={}\npreset={}\nvideo_kbps={}\ncodec={}\ntext_period_ms={}\nmic={}\nspeaker={}\n",
        s.name,
        s.bind_ip,
        s.ports.single as u8,
        join(&s.ports.rx),
        join(&s.ports.tx),
        join(&s.ports.to),
        s.cameras
            .get(s.cam_idx as usize)
            .cloned()
            .unwrap_or_default(),
        s.preset,
        s.video_kbps,
        s.codec.name(),
        s.p_period_ms,
        a.mic_sel.clone().unwrap_or_default(),
        a.spk_sel.clone().unwrap_or_default(),
    )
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
            "codec" => {
                s.codec = Codec::ALL
                    .into_iter()
                    .find(|c| c.name() == v.trim())
                    .unwrap_or(s.codec)
            }
            "bind_ip" => s.bind_ip = v.trim().into(),
            "single_port" => s.ports.single = flag(v),
            "rx_ports" => s.ports.rx = parse5(v).unwrap_or(s.ports.rx),
            "tx_ports" => s.ports.tx = parse5(v).unwrap_or(s.ports.tx),
            "send_to" => s.ports.to = parse5(v).unwrap_or(s.ports.to),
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

/// Network tab edits, applied together with Apply.
struct NetEdit {
    ports: Ports,
    to: [String; 5],
    bind: String,
}

impl NetEdit {
    fn from(s: &State) -> Self {
        NetEdit {
            ports: s.ports.clone(),
            to: s.ports.to.map(|ip| ip.to_string()),
            bind: s.bind_ip.clone(),
        }
    }
    /// The edited plan, or which address is invalid.
    fn parsed(&self) -> Result<Ports, String> {
        let mut p = self.ports.clone();
        for (i, t) in self.to.iter().enumerate() {
            p.to[i] = t
                .trim()
                .parse()
                .map_err(|_| format!("'{}' is not an IPv4 address", t.trim()))?;
        }
        Ok(p)
    }
}

struct App {
    st: Shared,
    rx: SharedRx,
    audio: AudioDevices,
    input: String,
    net: NetEdit,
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
        let to = s.dest(Stream::Text);
        let expect = s.text_expect(to);
        s.chat.push(Chat {
            from: "me".into(),
            text,
            delivered: 0,
            targets: expect.len(),
        });
        let Some(sock) = s.sock(Stream::Text) else {
            return;
        };
        let _ = sock.send_to(&buf, to);
        let now = Instant::now();
        let chat = s.chat.len() - 1;
        s.pending.insert(
            seq,
            Pending {
                buf,
                to,
                tries: 1,
                last: now,
                born: now,
                chat,
                expect,
                acked: HashSet::new(),
            },
        );
    }

    fn save_settings(&self) {
        let text = config_text(&self.st.lock().unwrap(), &self.audio);
        let _ = std::fs::write(cfg_path(), text);
    }

    fn apply_network(&mut self, ports: Ports) {
        {
            let mut s = self.st.lock().unwrap();
            s.ports = ports;
            s.bind_ip = self.net.bind.trim().to_string();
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
                    .on_hover_text("Sends every stream to 127.0.0.1 instead of the modem, to test the full encode → UDP → decode path on one laptop. Use headphones or mute to avoid audio feedback.")
                    .changed()
                {
                    s.loopback = lb;
                    if !lb {
                        let me = s.me;
                        s.peers.remove(&me);
                    }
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
                .selected_text(s.codec.name())
                .show_ui(ui, |ui| {
                    for c in Codec::ALL {
                        ui.selectable_value(&mut s.codec, c, c.name());
                    }
                    ui.add_enabled(false, egui::Button::new("AV1 (not built in)"));
                })
                .response
                .on_hover_text("H.265 needs about 30-50 % less bitrate than H.264 for the same picture, at more CPU. Receivers decode either automatically.");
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
            ui.small(format!(
                "video → {}   audio → {}",
                s.dest(Stream::Video),
                s.dest(Stream::Audio)
            ));
            ui.separator();
            ui.label("Local preview");
            if let Some(t) = &self.preview_tex {
                ui.add(egui::Image::new(t).max_size(egui::vec2(250.0, 141.0)));
            }
        });

        egui::Panel::right("chat").min_size(280.0).show(ui, |ui| {
            ui.heading("Text");
            ui.small(format!("One copy to {} (Network tab).", st.lock().unwrap().dest(Stream::Text)));
            let send = ui
                .horizontal(|ui| {
                    let r = ui.add(egui::TextEdit::singleline(&mut self.input).desired_width(200.0));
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
                        .on_hover_text("Sends the text in the box above again and again at this period. Each message is ACKed by every laptop that receives it, but never retried.");
                    ui.add(egui::DragValue::new(&mut s.p_period_ms).range(PERIOD_MS).suffix(" ms").speed(1));
                });
                if s.p_on {
                    s.p_text = self.input.clone(); // follows the box live
                    if self.input.is_empty() {
                        ui.colored_label(egui::Color32::LIGHT_RED, "Type a message above to start");
                    }
                }
                ui.small(format!("sent {}", s.p_sent));
                let mut ids: Vec<u32> = s.peers.keys().copied().collect();
                ids.sort();
                for id in &ids {
                    let p = &s.peers[id];
                    if p.p_acked > 0 {
                        let pct = p.p_acked as f64 * 100.0 / s.p_sent.max(1) as f64;
                        ui.small(format!("  ACKed by {}: {} ({pct:.1} %) · RTT {:.1} ms", p.label(*id), p.p_acked, p.p_rtt_ms));
                    }
                }
                for id in &ids {
                    let p = &s.peers[id];
                    let r = &p.ptext;
                    if r.rx > 0 {
                        ui.small(format!(
                            "From {}: {} received · loss {:.1} % · every {:.1} ms · \"{}\"",
                            p.label(*id),
                            r.rx,
                            r.loss_pct(),
                            r.interval_ms,
                            r.text
                        ));
                    }
                }
                if ui.small_button("Reset counters").clicked() {
                    s.p_sent = 0;
                    s.p_inflight.clear();
                    for p in s.peers.values_mut() {
                        (p.ptext, p.p_acked, p.p_rtt_ms) = (PeriodicRx::default(), 0, 0.0);
                    }
                }
                ui.separator();
            }
            egui::ScrollArea::vertical().stick_to_bottom(true).show(ui, |ui| {
                let s = st.lock().unwrap();
                for c in &s.chat {
                    let status =
                        if c.from == "me" { format!("  [{}/{} delivered]", c.delivered, c.targets) } else { String::new() };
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
                    let apply = network_tab(ui, &mut st.lock().unwrap(), &mut self.net);
                    if let Some(ports) = apply {
                        self.apply_network(ports);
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
        ui.label("No incoming video yet. On the other laptop: Camera on + Send video, and its Video 'Send to' must reach this laptop (broadcast or this laptop's IP, same port).");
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
                        "{}   {}  {:.0} fps  video {:.0} kbps  audio {:.0} kbps  lost frames {}  RTT {:.0} ms",
                        p.label(*id),
                        p.vcodec.map_or("", Codec::name),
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
                .text("kbps"),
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
        ui.label(format!(
            "actual tx: {:.0} kbps → {}",
            s.tx_kbps,
            s.dest(Stream::Test)
        ));
    });
    ui.small("One copy to the Link test 'Send to' address (Network tab). Rates count the UDP payload only (IP+UDP headers add 28 bytes per packet). Raise the rate until loss appears to find the modem's real capacity. Stop video first for a clean measurement.");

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

/// Returns the new plan when the user pressed Apply with valid addresses.
fn network_tab(ui: &mut egui::Ui, s: &mut State, net: &mut NetEdit) -> Option<Ports> {
    let mut apply = None;
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.heading("This laptop");
        egui::Grid::new("me").num_columns(2).show(ui, |ui| {
            ui.label("Name");
            ui.text_edit_singleline(&mut s.name);
            ui.end_row();
            ui.label("Bind IP");
            ui.text_edit_singleline(&mut net.bind)
                .on_hover_text("Local address to receive on. 0.0.0.0 = all interfaces; set the modem-side Ethernet IP to keep traffic off Wi-Fi.");
            ui.end_row();
        });

        ui.add_space(8.0);
        ui.heading("Streams");
        ui.label("Each packet is handed to the RF modem once; the modem delivers it over RF.");
        ui.small("Send to a broadcast address (e.g. 192.168.10.255) to reach every laptop, or to one laptop's IP to reach only it.");
        ui.checkbox(&mut net.ports.single, "Same port and address for all streams");
        egui::Grid::new("ports").striped(true).show(ui, |ui| {
            for h in ["Stream", "Receive on (local port)", "Send to (IP)", "Send to (port)"] {
                ui.strong(h);
            }
            ui.end_row();
            let rows: &[(Stream, &str)] = if net.ports.single { &[(Stream::Ctrl, "All streams")] } else { &STREAMS };
            for (st, name) in rows {
                let i = *st as usize;
                ui.label(*name);
                ui.add(egui::DragValue::new(&mut net.ports.rx[i]).range(1..=65535));
                let ok = net.to[i].trim().parse::<Ipv4Addr>().is_ok();
                let r = ui.add_sized([130.0, 20.0], egui::TextEdit::singleline(&mut net.to[i]));
                if !ok {
                    r.on_hover_text("not an IPv4 address");
                }
                ui.add(egui::DragValue::new(&mut net.ports.tx[i]).range(1..=65535));
                ui.end_row();
            }
        });
        ui.small("Separate ports let the RF modem prioritise by port, e.g. audio above video above link test. Receivers must listen on the port you send to.");
        let parsed = net.parsed();
        ui.horizontal(|ui| {
            let changed = parsed.as_ref().is_ok_and(|p| *p != s.ports) || net.bind.trim() != s.bind_ip;
            if ui.add_enabled(parsed.is_ok() && changed, egui::Button::new("Apply")).clicked() {
                apply = parsed.clone().ok();
            }
            if ui.button("Reset to defaults").clicked() {
                let single = net.ports.single;
                net.ports = Ports { single, ..Ports::default_plan() };
                net.to = net.ports.to.map(|ip| ip.to_string());
            }
            match &parsed {
                Err(e) => ui.colored_label(egui::Color32::LIGHT_RED, e),
                Ok(_) => ui.label(&s.net_status),
            };
        });
        if s.loopback {
            ui.colored_label(egui::Color32::LIGHT_YELLOW, "Loopback test is on: every stream goes to 127.0.0.1 instead.");
        }

        ui.add_space(8.0);
        ui.heading("Laptops heard");
        let mut ids: Vec<u32> = s.peers.keys().copied().collect();
        ids.sort();
        if ids.is_empty() {
            ui.label("None yet. They appear when their beacons arrive (Control stream).");
        }
        egui::Grid::new("heard").striped(true).show(ui, |ui| {
            for h in ["Name", "IP", "Their receive ports (ctrl/video/audio/text/test)", "Seen", ""] {
                ui.strong(h);
            }
            ui.end_row();
            for id in ids {
                let p = &s.peers[&id];
                ui.label(p.label(id));
                ui.label(p.ip.map_or("-".into(), |ip| ip.to_string()));
                ui.label(p.ports.map_or("?".into(), |pp| pp.map(|x| x.to_string()).join(" / ")));
                ui.label(p.last_seen.map_or("-".into(), |t| format!("{:.0}s ago", t.elapsed().as_secs_f64())));
                // a stream we send on a port they don't listen on never reaches them
                let mismatch = p.ports.is_some_and(|pp| !s.loopback && STREAMS.iter().any(|(st, _)| pp[*st as usize] != s.ports.tx(*st)));
                if mismatch {
                    ui.colored_label(egui::Color32::LIGHT_RED, "listens on other ports than we send to");
                } else {
                    ui.label("");
                }
                ui.end_row();
            }
        });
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
    let net = NetEdit::from(&state);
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
                net,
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
            ..Ports::default_plan()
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
    fn exactly_one_destination_per_stream() {
        let mut s = State::new();
        // default: everything to the broadcast address on 5004
        for (st, _) in STREAMS {
            assert_eq!(s.route(st).1, vec![SocketAddr::from((DEFAULT_TO, 5004))]);
        }
        // separate plan: each stream its own address and port, still one copy
        let b: Ipv4Addr = "10.0.0.255".parse().unwrap();
        let one: Ipv4Addr = "10.0.0.7".parse().unwrap();
        s.ports = Ports {
            single: false,
            rx: DEFAULT_PORTS,
            tx: [6000, 6001, 6002, 6003, 6004],
            to: [b, one, b, b, one],
        };
        assert_eq!(
            s.route(Stream::Video).1,
            vec![SocketAddr::from((one, 6001))]
        );
        assert_eq!(s.route(Stream::Audio).1, vec![SocketAddr::from((b, 6002))]);
        // peers heard add no extra copies
        s.peers.insert(
            1,
            Peer {
                ip: Some("10.0.0.2".parse().unwrap()),
                last_seen: Some(Instant::now()),
                ..Default::default()
            },
        );
        s.peers.insert(
            2,
            Peer {
                ip: Some("10.0.0.3".parse().unwrap()),
                last_seen: Some(Instant::now()),
                ..Default::default()
            },
        );
        assert_eq!(s.route(Stream::Text).1.len(), 1);
        // loopback: back to this laptop's own receive port
        s.loopback = true;
        assert_eq!(
            s.route(Stream::Video).1,
            vec![SocketAddr::from((Ipv4Addr::LOCALHOST, 5006))]
        );
    }

    #[test]
    fn text_receipts_expect_every_live_peer_on_broadcast() {
        let mut s = State::new();
        let a: IpAddr = "192.168.10.2".parse().unwrap();
        let b: IpAddr = "192.168.10.3".parse().unwrap();
        s.peers.insert(
            1,
            Peer {
                ip: Some(a),
                last_seen: Some(Instant::now()),
                ..Default::default()
            },
        );
        s.peers.insert(
            2,
            Peer {
                ip: Some(b),
                last_seen: Some(Instant::now()),
                ..Default::default()
            },
        );
        s.peers.insert(
            3,
            Peer {
                ip: Some("192.168.10.9".parse().unwrap()),
                ..Default::default()
            },
        ); // silent
        assert_eq!(
            s.text_expect(SocketAddr::from((DEFAULT_TO, 5004))),
            HashSet::from([a, b])
        );
        assert_eq!(s.text_expect(SocketAddr::new(b, 5004)), HashSet::from([b])); // unicast to one laptop
    }

    #[test]
    fn config_roundtrip_and_bad_lines() {
        let mut s = State::new();
        s.ports = Ports {
            single: false,
            rx: [5100, 5101, 5102, 5103, 5104],
            tx: [5200, 5201, 5202, 5203, 5204],
            to: ["10.1.1.255".parse().unwrap(); 5],
        };
        s.bind_ip = "192.168.10.1".into();
        s.codec = Codec::H265;
        let (tx, _rx) = mpsc::channel();
        let text = config_text(&s, &AudioDevices::new(tx, Some("Mic X".into()), None));
        let mut t = State::new();
        let (mic, spk) = apply_config(
            &mut t,
            &format!(
                "{text}garbage\nrx_ports=1,2\npreset=99\nsend_to=1.2.3.4,nope,1,1,1\ndest=1.2.3.4,1,1,1,1\n"
            ),
        );
        assert_eq!(
            (t.ports.clone(), t.bind_ip.clone()),
            (s.ports.clone(), s.bind_ip.clone())
        );
        assert_eq!((mic.as_deref(), spk), (Some("Mic X"), None));
        assert_eq!(t.preset, 2); // out of range ignored
        assert_eq!(t.codec, Codec::H265);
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

    #[test]
    fn decode_thread_follows_a_codec_switch() {
        use openh264::formats::{RgbSliceU8, YUVBuffer};
        let st: Shared = Arc::new(Mutex::new(State::new()));
        st.lock().unwrap().peers.insert(7, Peer::default());
        let (tx, rx) = mpsc::channel();
        let st2 = st.clone();
        let worker = thread::spawn(move || media::video_decode_thread(st2, rx));
        let p = &PRESETS[0];
        for c in [Codec::H264, Codec::H265, Codec::H264] {
            let mut enc = codec::new_encoder(c, p.w, p.h, p.fps, 300).unwrap();
            enc.force_key();
            for t in 0..5 {
                let rgb = media::test_pattern(p.w, p.h, t);
                let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(&rgb, (p.w, p.h)));
                if let Some((data, _)) = enc.encode(&codec::Yuv::from_source(&yuv)) {
                    tx.send((7, c, data)).unwrap();
                }
            }
        }
        drop(tx);
        worker.join().unwrap();
        let s = st.lock().unwrap();
        let peer = &s.peers[&7];
        assert!(
            peer.frames >= 14,
            "only {} of 15 frames decoded across the switches",
            peer.frames
        );
        assert!(!peer.wait_key);
        assert_eq!(peer.video.as_ref().map(|v| v.resolution()), Some([p.w, p.h]));
    }

    fn frag(key: bool, idx: u16, cnt: u16, data: &[u8]) -> Vec<u8> {
        let mut b = vec![Codec::H264 as u8, key as u8];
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
        assert_eq!(rx.try_recv().unwrap(), (1, Codec::H264, b"abcd".to_vec()));
        // frame 1 loses a fragment, frame 2 (P-frame) must be dropped, frame 3 (key) delivered
        p.on_video(1, 1, &frag(false, 0, 2, b"x"), &tx);
        p.on_video(1, 2, &frag(false, 0, 1, b"p"), &tx);
        assert!(p.wait_key && rx.try_recv().is_err());
        assert_eq!(p.vlost, 1);
        p.on_video(1, 3, &frag(true, 0, 1, b"k"), &tx);
        assert_eq!(rx.try_recv().unwrap(), (1, Codec::H264, b"k".to_vec()));
        assert!(!p.wait_key);
        // garbage never panics
        p.on_video(1, 4, &[Codec::H264 as u8, 0, 5, 0, 1, 0], &tx);
        p.on_video(1, 4, &[9, 9], &tx);
    }
}
