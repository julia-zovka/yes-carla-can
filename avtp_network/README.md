# AVTP camera network

The AVTP side of **Yes, CARLA CAN**: live video from the CARLA ego vehicle's
cameras is encoded as **H.264 / MPEG-TS** and carried over **AVTP (IEEE 1722,
IEC 61883-4 format)** across a virtual Layer-2 network built from Linux network
namespaces.

Two nodes sit on that network, besides the sender itself:

- `corrupted_node.py` — an in-line node the stream has to pass through on its
  way from the cameras to the switch. It can forward every frame untouched, or
  deliberately corrupt detected I-frames before forwarding them — either way,
  what it forwards is what every node plugged into the switch sees. It can
  optionally open its own `ffplay` window (`--display`) to show exactly what
  it's forwarding;
- **the engine** — the vehicle controls module, downstream of the switch. Its
  `AvtpReceiver` reads the forwarded stream on `veth-r`, the **decision
  engine** decodes it and, when a driving model is engaged, drives the vehicle
  through the virtual CAN bus.

```
camera ──AVTP──► corrupted_node ──► switch (br0) ──► [decision engine] ──► vehicle controls ──CAN──► vehicle
```

The switch is a normal bridge — any further node plugged into `br0` later gets
the same (possibly corrupted) copy automatically, with no change needed in
`corrupted_node.py`.

Every layer — the virtual Ethernet wires, the AVTP/CIP headers, the MPEG-TS
packing — is implemented explicitly so that each step can be inspected,
captured, and understood.

The AVTP network is **opt-in**: it is only created when the environment is
started with `--avtp` (or `--tcp`, which implies it).

---

## Table of Contents

1. [Quick start](#quick-start)
2. [Architecture](#architecture)
3. [How it works](#how-it-works)
4. [Packet format](#packet-format)
5. [Files](#files)
6. [Usage reference](#usage-reference)
7. [Logs and captures](#logs-and-captures)
8. [Running the receiver standalone](#running-the-receiver-standalone)
9. [Inspecting the traffic](#inspecting-the-traffic)

---

## Quick start

All commands are run from the project root.

**1. Bring the environment up**

```bash
./1_up_environment.sh --avtp      # optional: --map Town01 --camera-rig <file> --model cruise
./1_up_environment.sh --tcp       # TCP model: 3 cameras, --sync, Epic quality (see autonomy/README.md)
```

This starts CARLA, creates the AVTP network (`setup.sh --capture`), moves
`veth-s` and `veth-r` to the host, creates the CAN buses, starts
`corrupted_node.py` in pass-through mode, and then the CARLA client and the
vehicle controls module (with the receiver and the decision engine inside).

Once the windows appear:

- the engine's **ffplay** window ("AVTP Live Stream") shows the camera as
  received after the corrupted node and the switch;
- the corrupted node's own ffplay window (`--display`) shows what it forwards;
- the vehicle controls window shows the AVTP reception counters (`AVTP rx: …`)
  in its top-left corner, and the decoded frames per second of every camera;
- in the CARLA client window, `M` pauses/resumes all the camera streams.

If the ffplay windows do not open, allow root processes to use your X display
with `xhost +local:root` and start again (`1_up_environment.sh` already tries
`xhost +local:sudo`).

**2. Let the model drive (if one was loaded with `--model` / `--tcp`)**

Press **`Y`** in the vehicle controls window to engage the model; braking
disengages it (driver takeover). See `autonomy/README.md`.

**3. Turn the attack on or off at any time**

```bash
sudo kill -USR1 $(pgrep -f corrupted_node.py)
```

The engine sees the effect on the very next I-frame.

**4. Tear down**

```bash
./2_down_environment.sh
```

---

## Architecture

```
 ┌──────────────────────────────────────────────┐      ┌──────────────────────┐
 │                root namespace                 │      │     switch  (ns)     │
 │                                               │      │                      │
 │  CARLA_client_module.py                      │      │   Linux bridge br0   │
 │  └ sensors/camera.py (one per rig camera)    │      │   (forwards L2       │
 │    (H.264 → MPEG-TS → AVTP, raw socket)      │      │    frames, no IP,    │
 │          │                                   │      │    no STP)           │
 │        veth-s                                │      │                      │
 │          │                                   │      │                      │
 │          ▼                                   │      │   ┌────────────┐     │
 │     veth-s-cn                                │      │   │ veth-cn-sw │     │
 │          │                                   │      │   └─────┬──────┘     │
 │          ▼                                   │      │         │ br0        │
 │  corrupted_node.py                           │      │   ┌─────┴──────┐     │
 │  (forward untouched, or corrupt              │      │   │ veth-r-sw  │     │
 │   I-frames in flight — SIGUSR1 toggles;      │      │   └─────┬──────┘     │
 │   optional --display shows what it sends)    │      │         │            │
 │          │                                   │      │  tcpdump → avtp.pcap │
 │          ▼                                   │      │         │            │
 │       veth-cn ────────────────────────────────┼──────┼─────────┘ (in)       │
 │                                               │      │         │            │
 │  vehicle_controls_module.py  (the engine)    │      │         │            │
 │  ├ AvtpReceiver (thread)                     │      │         │            │
 │  │  ├─► ffplay (live window)                 │      │         │            │
 │  │  ├─► avtp_<camera>.ts (run folder)        │      │         │            │
 │  │  └─► DecisionEngine.on_ts_data()          │      │         │            │
 │  └ DecisionEngine.apply(control)             │      │         │            │
 │        veth-r ◄───────────────────────────────┼──────┼─────────┘ (out)      │
 │          │                                   │      │                      │
 │        vcan0 ──► CARLA                       │      │                      │
 └──────────────────────────────────────────────┘      └──────────────────────┘

 EtherType: 0x22F0 (AVTP)   ·   Pure Layer 2   ·   No IP addresses
```

| Namespace | Role | Interfaces |
|---|---|---|
| root (host) | Camera sender, in-line corrupted node, engine (vehicle controls) | `veth-s`, `veth-s-cn`, `veth-cn`, `veth-r`, `vcan0` |
| `switch` | Bridges traffic from the corrupted node to the engine; packet capture | `veth-cn-sw`, `veth-r-sw`, `br0` |
| `sender` / `receiver` | Created by `setup.sh`; left empty once `veth-s` / `veth-r` are moved to the host | — |

The nodes are connected by **veth (virtual Ethernet) pairs** — a Linux
primitive that works like a patch cable: anything written into one end comes
out the other, and nothing comes out unless something is actively listening
and re-sending on the other end. A veth pair is always exactly **two**
interfaces, nothing more; a bridge like `br0` is the thing that can have many
ports.

How the network is built:

1. `setup.sh` creates three namespaces (`sender`, `switch`, `receiver`), the
   bridge `br0` inside `switch`, and three veth pairs:
   `veth-s ↔ veth-s-cn`, `veth-cn ↔ veth-cn-sw` and `veth-r ↔ veth-r-sw`.
   Only the `-sw` ends are attached to `br0`.
2. `1_up_environment.sh --avtp` then moves `veth-s` and `veth-r` into the host
   namespace. The corrupted node's veths (`veth-s-cn`, `veth-cn`) are already
   there. The CARLA client (sender), the corrupted node and the vehicle
   controls (engine) all run on the host, so they can reach `vcan0`, the CARLA
   server on localhost and their AVTP interfaces at the same time. Frames still
   travel through `br0` in the `switch` namespace.
3. With `--capture`, `tcpdump` records every AVTP frame crossing `br0` — that
   is, **after** the corrupted node: the `.pcap` shows what the engine got.

### Why there are two separate veth pairs around the corrupted node

This is the part that's easy to misread from the diagram: `veth-s-cn` and
`veth-cn` are **two different pairs**, not one interface with two names.

- **`veth-s` ↔ `veth-s-cn`** is the pair between the cameras and the
  corrupted node. The cameras' raw sockets send on `veth-s`; whatever they
  send comes out the other end, `veth-s-cn`, which is where
  `corrupted_node.py` has its *receiving* socket bound.
- **`veth-cn` ↔ `veth-cn-sw`** is a completely separate pair, between the
  corrupted node and the switch. `corrupted_node.py` has a second,
  *sending* socket bound to `veth-cn`; whatever it sends there comes out
  `veth-cn-sw`, which is plugged into `br0` as a bridge port.

`corrupted_node.py` therefore has two sockets open at once — one on each
pair — and its whole job is to shuttle frames from the first pair to the
second, deciding frame by frame whether to alter them first. This is exactly
how a real in-line network tap or "bump in the wire" device works: it needs
one interface facing upstream (the cameras) and a *different* interface facing
downstream (the switch), because a single interface can't simultaneously be
"the thing the camera talks to" and "a port on the bridge" — if it tried to
be both, the camera's frames would reach the bridge directly, with nothing in
between to intercept them.

Put differently: **`veth-s` never touches `br0` at all.** The only way for a
frame to get from the cameras to the switch is to be read on `veth-s-cn` and
explicitly re-sent on `veth-cn` by `corrupted_node.py`'s own code. That's what
makes it "in-line" rather than a passive tap — there is no wire the cameras'
traffic could take that bypasses it.

Two more details explain the layout:

- **Why the sender, the corrupted node and the engine live in the root
  namespace.** The cameras run inside the CARLA client, which needs the CARLA
  server on `127.0.0.1`. The engine needs `vcan0` to send controls and read
  the ego state, and the same server for the route map.
- **Why any future node would see the same stream.** The stream is sent to
  the AVTP multicast MAC `91:e0:f0:00:fe:00`, so the bridge floods every
  frame it receives on `veth-cn-sw` to all of its other ports. Today that's
  only `veth-r-sw`; plugging in another port later gets the exact same copy
  with no change to `corrupted_node.py`.

No IP addresses are assigned anywhere. AVTP is a **Layer-2 protocol**
(EtherType `0x22F0`) and travels directly inside Ethernet frames.

---

## How it works

### 1. Sender — the CARLA cameras (`sensors/camera.py`)

One `RGBCameraSensor` per camera of the **camera rig** (`data/camera_rigs/*.json`;
`hood.json` by default, `tcp.json` for TCP's left/front/right cameras), created
only when the client runs with `--avtp`. Each camera has its own resolution,
fov, frame rate, pose and **AVTP stream ID**, all taken from the rig.

```
CARLA RGB camera (resolution / fps from the rig)
      │
      ▼
 PyAV / FFmpeg  ──►  H.264 (ultrafast, zerolatency, keyframe every 5 frames)
      │
      ▼
 MPEG-TS muxer  ──►  188-byte TS packets  ──►  + 4-byte SPH  =  192-byte blocks
      │
      ▼
 fragment_mpegts_stream()  ──►  raw AVTP frames (stream ID of this camera)
      │
      ▼
 AF_PACKET socket  ──►  veth-s  ──►  veth-s-cn  (corrupted_node.py — not br0 directly)
```

Each camera frame is encoded and sent as one tight burst of AVTP frames; the
next burst follows on the next camera tick. SPS/PPS headers are repeated in the
stream so a listener can join at any time. A keyframe produces a much larger
burst than a delta frame — large enough that the corrupted node can tell
keyframes apart from delta frames just by counting packets per burst.
`veth-s` only reaches `veth-s-cn`; it is never attached to `br0`.

`M` in the CARLA client window pauses/resumes every camera of the rig (no
frames are encoded or sent while paused; the CARLA sensors keep running).

### 2. Corrupted node — in-line attacker (`corrupted_node.py`)

```
veth-s-cn
  │
  ▼
AF_PACKET socket (EtherType 0x22F0, 16 MB kernel buffer)
  │
  ▼
parse_mpegts_stream_packet()  ──►  ts_data
  │
  ▼
corruption enabled? ──no──► forward raw frame untouched
  │
 yes
  │
  ▼
CorruptionTester.maybe_corrupt(ts_data)  (burst-size heuristic: classifies a
  burst as an I-frame once it has grown past a packet-count threshold, then
  corrupts it — syncbyte / zero-fill / bit-flip)
  │
  ▼
splice_ts_payload()  ──►  raw frame with the corrupted bytes spliced back in
  │
  ▼
AF_PACKET socket  ──►  veth-cn  ──►  veth-cn-sw  ──►  br0
```

It is always in the path between the cameras and the switch, so it always has
to decide, frame by frame, whether to forward what it got or forward a
corrupted version of it:

- **Pass-through by default.** On startup it forwards every frame unchanged,
  so the environment behaves exactly like a clean network until the attack is
  switched on.
- **`SIGUSR1` toggles the attack live**, without restarting the process or
  interrupting the stream: `sudo kill -USR1 <pid>` flips corruption on, and
  flips it off again on the next signal. The PID is printed on startup and
  logged to `corrupted_node.log` in the run folder by `1_up_environment.sh`.
- Optional `--display` opens an `ffplay` window showing exactly what is being
  forwarded (clean or corrupted); optional `--output-dir` saves that same
  forwarded stream to a `.ts` file. Both reflect what leaves on `veth-cn`, not
  what arrived on `veth-s-cn`.
- It also tracks packets received, forwarded, corrupted, and lost, logging a
  summary line periodically and a full report on shutdown.

> **Multi-camera rigs.** The corrupted node currently treats everything it
> receives as one stream: the `sequence_num` loss counter, the burst-size
> I-frame detection and the injection template are not separated by stream
> ID. With a single-camera rig (`hood.json`) this is exact; with several
> cameras (`tcp.json`) the loss counts are not meaningful and bursts of
> different cameras can be mixed.

### 3. Engine — receiver + decision engine (`vehicle_controls_module.py`)

**Receiver: `receiver.py`.** `AvtpReceiver` opens a raw socket bound to
EtherType `0x22F0` on `veth-r` (16 MB kernel receive buffer) and runs the
receive loop in a background thread. It plays the network part of what
`camera_autopilot.py` used to do. Every camera of the rig is a separate AVTP
stream with its own stream ID. `AvtpReceiver.handle_packet()` reads the
stream ID (`avtp.parse_stream_id()`, bytes 18–25) and hands the packet to that
stream's `ReceiverState`, which:

1. extracts the TS packets with `avtp.parse_mpegts_stream_packet()`;
2. checks the stream's AVTP `sequence_num` and counts lost packets (sequence
   numbers are per stream);
3. writes the TS data to `avtp_<camera>.ts`;
4. passes it to the `on_ts_data(camera, data)` callback (the decision engine);
5. feeds ffplay through a pipe, after an initial 3264-byte de-jitter buffer.
   Only one stream is shown: `--video-stream`, default the first camera.

Streams whose ID is not in the rig are still received and saved as
`avtp_<stream id in hex>.ts`.

`stop()` closes the socket, the file and ffplay, and prints a reception
summary. The vehicle controls module calls it on ESC, Ctrl-C and SIGTERM
(`2_down_environment.sh`).

**Decision engine: `decision_engine.py`.** `DecisionEngine` sits between the
streams and the CAN output.

- **Video in:** each camera's MPEG-TS data is decoded into RGB frames by a
  `StreamDecoder` (`autonomy/inputs/video.py`) in its own thread: a small TS
  demuxer extracts the H.264 elementary stream, which PyAV decodes.
  `DecisionEngine.latest_frame(camera)` returns the most recent frame.
- **Model:** with `--model` (e.g. `cruise`, `tcp`), a driving model runs in its
  own thread while engaged (`Y`), from the latest frames, the ego state read
  from CAN and the route. See `autonomy/README.md`.
- **Control out:** every control produced by the keyboard passes through
  `DecisionEngine.apply(control)` before it is sent on the CAN bus. With the
  model engaged and a fresh command, throttle, steer and brake come from the
  model; otherwise (no model, model off, stale command, driver braking) the
  keyboard's control is sent unchanged.

The engine has no way to tell a clean frame from a corrupted one except by how
well it decodes. A lost or corrupted AVTP packet damages the frame it belongs
to; decoding recovers at the next keyframe (the sender emits one every 5
frames). If the decoded video stops, the model has no fresh command and the
keyboard keeps control.

---

## Packet format

The stream uses AVTP **subtype `0x00`** (IEC 61883/IIDC) carrying MPEG-TS as
defined by **IEC 61883-4**. Every AVTP frame is 430 bytes:

```
┌───────────┬──────────────────────┬──────────┬───────────────────┬───────────────────┐
│ Ethernet  │ AVTP 61883 header    │ CIP      │ block 1           │ block 2           │
│ 14 B      │ 24 B                 │ 8 B      │ SPH 4 B + TS 188 B│ SPH 4 B + TS 188 B│
└───────────┴──────────────────────┴──────────┴───────────────────┴───────────────────┘
 offset 0     14                     38         46 (TS sync 0x47 at 50)
```

| Field | Value |
|---|---|
| Destination MAC | `91:e0:f0:00:fe:00` (AVTP multicast, IEEE 1722 Annex B) |
| EtherType | `0x22F0` |
| AVTP subtype | `0x00` (IEC 61883/IIDC) |
| `sequence_num` | byte 16; per-stream packet counter, wraps at 255 (used for loss detection) |
| `stream_id` | bytes 18–25; one per camera of the rig (`0xAABBCCDDEEFF0001` by default) |
| `stream_data_length` | `0x0188` = 392 B (CIP + 2 blocks) |
| 1394 tag/channel, tcode | `0x5F`, `0xA0` |
| CIP header | `3F 06 C4 <DBC> A0 00 00 00`; FMT = MPEG-TS, DBC increases by 16 per packet |
| SPH | 4-byte source packet header (timestamp) in front of each 188-byte TS packet |

The last packet of an encoded frame is padded with null TS packets
(PID `0x1FFF`) when needed.

The `avtp.py` library exposes these helpers:

| Function | Used by | Purpose |
|---|---|---|
| `fragment_mpegts_stream()` | cameras | Packs 192-byte source packets into raw AVTP frames, two per frame, padding the last one with null TS packets |
| `parse_mpegts_stream_packet()` | corrupted node, receiver | Finds the TS sync byte (`0x47`) and returns the 188-byte TS packets of a frame |
| `parse_stream_id()` | receiver | Reads the 64-bit stream ID, to tell the cameras apart |
| `locate_ts_payload()` | corrupted node | Locates the TS payload inside a raw frame, without extracting it |
| `splice_ts_payload()` | corrupted node | Writes modified TS bytes back into a raw frame at the same offsets, so the frame that gets forwarded reflects the corruption |

---

## Files

```
yes-carla-can/
├── 1_up_environment.sh        # Starts CARLA, the AVTP network, the CAN bus and all modules
├── 2_down_environment.sh      # Stops everything and removes the virtual networks
├── CARLA_client_module.py     # CARLA client (spawns the vehicle, the rig's cameras and sensors)
├── vehicle_controls_module.py # Keyboard controls + the engine (receiver + decision engine)
├── decision_engine.py         # Between the streams/CAN state and the CAN controls
├── autonomy/                  # Video decoding, CAN state, driving models (cruise, tcp), navigation
├── data/camera_rigs/          # Camera rigs: hood.json (default), tcp.json
├── sensors/
│   ├── camera.py              # RGB camera + H.264/MPEG-TS encoder + AVTP sender
│   └── camera_rig.py          # Loads a camera rig JSON
└── avtp_network/
    ├── setup.sh               # Namespaces, veth pairs and bridge: setup / teardown
    ├── avtp.py                # AVTP IEC 61883-4 packing and parsing helpers
    ├── corrupted_node.py      # In-line node: forwards clean, or corrupts in flight (toggle via SIGUSR1)
    ├── corruption.py          # Burst-detection + corruption logic used by corrupted_node.py
    ├── receiver.py            # AvtpReceiver / ReceiverState (inside the engine; also standalone)
    └── README.md
```

### Prerequisites

- Linux (namespaces, veth and vcan require the Linux kernel)
- `iproute2` (`ip` command) — standard on most distros
- `ffmpeg` (provides `ffplay`) — for the live windows
- `tcpdump` — for the packet capture
- CARLA 0.9.15 and the project's Conda environment, with `av` (PyAV),
  `opencv-python`, `numpy`, `scapy`, `pygame` and the `carla` client
- `sudo` / root access — raw sockets and namespace setup need elevated
  privileges

---

## Usage reference

### `setup.sh`

```
sudo bash avtp_network/setup.sh [--capture [--capture-dir <dir>]] [--teardown]
```

| Flag | Description |
|---|---|
| *(none)* | Create the namespaces, the veth pairs (including the in-line `veth-s-cn`/`veth-cn` pair) and the bridge |
| `--capture` | Also start `tcpdump` on `br0`; write AVTP frames to a timestamped `.pcap` file |
| `--capture-dir <dir>` | Write `<dir>/avtp.pcap` and `<dir>/tcpdump.log` (without it: `./avtp_capture_<timestamp>.pcap`) |
| `--teardown` | Stop the capture and delete all namespaces and interfaces |

You normally do not call it directly: `1_up_environment.sh --avtp` and
`2_down_environment.sh` do.

### `corrupted_node.py`

```
sudo -E PYTHONPATH=. "$CONDA_PREFIX/bin/python" avtp_network/corrupted_node.py [options]
```

| Option | Default | Description |
|---|---|---|
| `--in-interface` / `-i` | `veth-s-cn` | Interface facing the sender — where frames are read from |
| `--out-interface` / `-o` | `veth-cn` | Interface facing the switch — where frames (clean or corrupted) are written to |
| `--corrupt-mode` | `syncbyte` | Kind of alteration: `syncbyte`, `zero` or `bitflip` |
| `--corrupt-iframe-threshold` | `150` | Burst size (packets) from which a burst is treated as a keyframe |
| `--corrupt-gap-ms` | `4.0` | Gap between packets that marks the start of a new burst |
| `--inject` | off | Start with injection of forged frames ON (copies of the last frame with an out-of-order `sequence_num`); without it, it starts off until `SIGUSR2` |
| `--inject-interval-s` | `0.02` | Interval between injected frames |
| `--replay-capture` | off | Keep the last complete forwarded burst in memory, so `SIGHUP` can replay it |
| `--display` | off | Show the forwarded stream (clean or corrupted) in `ffplay` |
| `--output-dir` | *(none)* | Save the forwarded stream as a timestamped `.ts` file |

While running, it is controlled with signals, without restarting it:

| Signal | Effect |
|---|---|
| `SIGUSR1` | Toggle corruption on / off |
| `SIGUSR2` | Toggle injection of forged frames on / off |
| `SIGHUP` | Replay the last captured burst (needs `--replay-capture`) |

```bash
sudo kill -USR1 $(pgrep -f corrupted_node.py)
```

`corrupted_node.py` is the only thing writing onto `veth-cn` — don't run a
second instance alongside the one started by `1_up_environment.sh`, which
would double-forward (and possibly double-corrupt) every frame onto `br0`.

### AVTP options of the modules

| Module | Option | Description |
|---|---|---|
| `CARLA_client_module.py` | `--avtp` | Create the rig's cameras and stream them on `veth-s` |
| | `--camera-rig` | Camera rig JSON (default `data/camera_rigs/hood.json`) |
| `vehicle_controls_module.py` | `--avtp` | Start the receiver and the decision engine |
| | `--avtp-interface` | Interface to listen on (default `veth-r`) |
| | `--log-dir` | Folder for `avtp_<camera>.ts` (`1_up` passes the run folder) |
| | `--camera-rig` | Same rig as the client, to name the streams |
| | `--video-stream` | Camera shown in ffplay (default: the first of the rig) |
| | `--no-video-window` | Do not open ffplay (the `.ts` is still saved) |
| | `--model` / `--model-config` | Driving model run by the decision engine (see `autonomy/README.md`) |

---

## Logs and captures

Every run of `1_up_environment.sh` writes its logs to
`traffic_logs/run_<YYYYmmdd_HHMMSS>/`, so CAN and AVTP data of the same run
stay together:

| File | Written by | When |
|---|---|---|
| `can.log` | `candump` on `vcan0` | always |
| `avtp.pcap` | `tcpdump` on `br0` (switch namespace), after the corrupted node | `--avtp` |
| `tcpdump.log` | `tcpdump` messages | `--avtp` |
| `avtp_<camera>.ts` | receiver in the engine, one per camera | `--avtp` |
| `corrupted_node.log` | `corrupted_node.py` output (PID, counters, attack on/off) | `--avtp` |

The folder of the latest run is stored in `traffic_logs/.current_run` and is
printed by both `1_up_environment.sh` and `2_down_environment.sh`. Files
written by root processes (`avtp.pcap`, `avtp_<camera>.ts`) are owned by root but
readable by everyone.

Play back the received video (what the engine got, after the corrupted node):

```bash
ffplay traffic_logs/run_<timestamp>/avtp_hood.ts     # default rig
ffplay traffic_logs/run_<timestamp>/avtp_left.ts     # TCP rig: front, left, right
ffplay forwarded_stream_<timestamp>.ts               # saved by corrupted_node.py --output-dir
```

---

## Running the receiver standalone

For debugging, the receiver can also run on its own while the environment is
up with `--avtp` (stop the one inside the vehicle controls module first, or use
another interface, as both would save to the same file):

```bash
sudo -E DISPLAY=$DISPLAY PYTHONPATH=. "$CONDA_PREFIX/bin/python" \
    avtp_network/receiver.py -i veth-r -o traffic_logs/run_<timestamp> \
    --camera-rig data/camera_rigs/tcp.json --video-stream left
```

| Option | Default | Description |
|---|---|---|
| `--interface` / `-i` | `veth-r` | Network interface to listen on |
| `--output-dir` / `-o` | *(none)* | Save each stream as `<dir>/avtp_<camera>.ts` |
| `--camera-rig` | `data/camera_rigs/hood.json` | Camera rig mapping stream IDs to camera names |
| `--video-stream` | first camera | Camera shown in ffplay |
| `--timeout` / `-t` | *(none)* | Stop after N seconds without packets |
| `--no-video-window` | off | Do not open ffplay |

---

## Inspecting the traffic

### Live terminal view

```bash
sudo ip netns exec switch tcpdump -i br0 -e ether proto 0x22F0
```

This only shows what the corrupted node already forwarded onto `br0` — to see
what the cameras actually sent before the node touched it, capture on
`veth-s-cn` instead (in the root namespace):

```bash
sudo tcpdump -i veth-s-cn -e ether proto 0x22F0
```

### Live in Wireshark

While the environment is up with `--avtp`, Wireshark can show the stream live.
Pick one of the following:

```bash
# 1. On a host interface: veth-r (engine side, after the corrupted node)
#    or veth-s-cn (sender side, before it)
wireshark -k -i veth-r -f "ether proto 0x22F0"

# 2. At the switch: br0 is inside the "switch" namespace, so pipe tcpdump in
sudo ip netns exec switch tcpdump -i br0 -U -w - ether proto 0x22F0 | wireshark -k -i -

# 3. Follow the capture file of the current run while it is being written
tail -c +1 -f traffic_logs/run_<timestamp>/avtp.pcap | wireshark -k -i -
```

Option 1 needs root, or your user in the `wireshark` group
(`sudo usermod -aG wireshark $USER`, then log in again). Without it, the
Wireshark GUI shows "You don't have permission to capture on local interfaces"
and hides the veth interfaces from the interface list. Once the permission is
set, you can also just pick `veth-r` or `veth-s-cn` on the Wireshark welcome
screen. Use the display filter `ieee1722` to show only AVTP frames. The video
stream produces a high frame rate, so pause the capture to inspect individual
packets.

### From the recorded capture

```bash
tshark -r traffic_logs/run_<timestamp>/avtp.pcap -c 5
wireshark traffic_logs/run_<timestamp>/avtp.pcap
```

Wireshark has a built-in IEEE 1722 dissector and decodes the AVTP header,
stream ID and sequence numbers directly from the capture.