# LW-Mesh Tester

A Windows app for testing what an RF modem link can carry. Each laptop connects to its RF modem over Ethernet; the modems bridge the link (point-to-point or mesh). The app sends **live camera video, microphone audio, text and calibrated test traffic** between laptops and shows exactly what arrives.

![Block diagram](Block-dia.png)

## Download

Get `LW-Mesh-Tester.exe` from [Releases](../../releases). It is a single file: no installer, no runtime, no codec pack. Windows 10/11 64-bit.

## Documentation

- [User Manual (PDF)](docs/LW-Mesh-Tester_User-Manual.pdf): setup, every screen, measuring the link, troubleshooting, settings file
- [Technical Report (PDF)](docs/LW-Mesh-Tester_Technical-Report.pdf): architecture, packet format byte by byte, video and audio pipelines, statistics, bandwidth budget, test results

## Quick start (each laptop)

1. Give the Ethernet port going to the RF modem a static IP on the same subnet on every laptop, e.g. `192.168.10.1`, `192.168.10.2`, mask `255.255.255.0`.
2. Run `LW-Mesh-Tester.exe`. When Windows Firewall asks, allow it on Private networks.
3. Every stream goes **once** to the broadcast address `192.168.10.255`; the RF modem delivers it to every node. Other laptops appear in **Network → Laptops heard** within about 2 s.
4. **Media** panel: pick camera (or *Test pattern*), quality 144p–720p, codec (H.264 or H.265), mic, speaker; tick *Camera on*, *Send video*, *Send audio*.
5. **Text** panel: send messages with delivery receipts, or tick *Send periodically* to repeat a message every N ms (5–60 000).
6. **Link test & stats**: send dummy packets at a set rate to find the link's real capacity; per-peer loss, jitter, RTT, kbps and fps.

One laptop only? Tick **Loopback test** to run the whole encode → UDP → decode path through `127.0.0.1`.

## Features

| Area | What it does |
| --- | --- |
| Video | H.264 (OpenH264) or H.265 (x265 / libde265), chosen per sender and decoded automatically; presets 144p / 240p / 360p / 480p / 720p, bitrate 50–4000 kbps, keyframe recovery after loss |
| Audio | Opus 24 kbps, 20 ms frames, in-band FEC, loss concealment, jitter buffer, multi-sender mixing, selectable mic and speaker |
| Text | Reliable chat (ACK + retry, delivery receipts) and periodic text with ACK %, ACK RTT, receive loss and interval |
| Ports | One port for everything (5004) or a separate UDP port per stream so the modem can prioritise by port: Control 5004, Video 5006, Audio 5008, Text 5010, Link test 5012 (all editable, applied live) |
| Delivery | The laptop hands each packet to its modem exactly once. Each stream has one send-to address and port: the subnet broadcast (default, reaches every node) or one laptop's IP |
| Stats | Loss (1 s and per run), RFC 3550 jitter, RTT, reordering, kbps, fps, lost frames, live graphs |
| Settings | Saved to `LW-Mesh-Tester.cfg` next to the exe |

## Protocol in brief

Every packet is one UDP datagram: a 21-byte little-endian header (`LWM2` magic, type, node ID, sequence, µs timestamp) followed by a type-specific payload. No footer and no application checksum: Ethernet FCS, the modem's link-layer CRC and the UDP checksum already cover every byte, so corruption shows up as loss. Video frames are split into ≤ 1150-byte fragments so no packet exceeds the Ethernet MTU. Full packet layouts are in `src/main.rs` (`encode`, `decode`, packet type constants) and `src/media.rs`.

## Build from source

Requires the Rust MSVC toolchain, Visual Studio C++ build tools, CMake, Ninja and NASM (build machine only). The H.265 libraries are git submodules, so clone with submodules:

```
git clone --recursive https://github.com/abhikr1436/Modem-Test_IP_Cam_Mic_TLM.git   # or: git submodule update --init
cargo build --release      # target/release/lwmesh.exe
cargo test --release       # unit tests
cargo test --release -- --ignored --nocapture   # hardware tests: real camera + every audio device
```

The C runtime is linked statically (`.cargo/config.toml`), and OpenH264, x265, libde265, Opus and mozjpeg are compiled in (`build.rs` builds x265 and libde265 with CMake), so the exe depends only on DLLs that ship with Windows.

## Limitations

No encryption or authentication; radios often send broadcast frames without link-layer retries (measure with the link test); in real-time zero-latency mode H.265 saved only 3–6 % bitrate over H.264 on a static indoor scene (compare both on your link); IPv4 only; all laptops must run the same build.

## Licence

GPL-3.0 (see [LICENSE](LICENSE)), because the exe links x265 (GPL-2.0-or-later) and libde265 (LGPL-3.0). Other components: OpenH264 (BSD-2-Clause), Opus (BSD-3-Clause), mozjpeg (IJG/BSD), Rust crates under MIT/Apache-2.0.
