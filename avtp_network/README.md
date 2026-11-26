# virtual-avtp-network

The AVTP side of **Yes, CARLA CAN**: live video from the CARLA front camera is
encoded as **H.264 / MPEG-TS** and carried over **AVTP (IEEE 1722, IEC 61883-4
format)** across a virtual Layer-2 network built from Linux network namespaces.

Two nodes sit on that network, besides the sender itself:

- `corrupted_node.py` — an in-line node the stream has to pass through on its
  way from the camera to the switch. It can forward every frame untouched, or
  deliberately corrupt detected I-frames before forwarding them — either way,
  what it forwards is what every node plugged into the switch sees. It can
  optionally open its own `ffplay` window (`--display`) to show exactly what
  it's forwarding;
- `camera_autopilot.py` — a camera-based autopilot, downstream of the switch,
  that decodes the forwarded stream and drives the vehicle through the
  virtual CAN bus.

The switch currently only fans the stream out to the autopilot, but it's a
normal bridge — any further node plugged into `br0` later gets the same copy
automatically, with no change needed in `corrupted_node.py`.

Every layer — the virtual Ethernet wires, the AVTP/CIP headers, the MPEG-TS
packing — is implemented explicitly so that each step can be inspected,
captured, and understood.

---

## Table of Contents

1. [Architecture](#architecture)
2. [How It Works](#how-it-works)
3. [Project Structure](#project-structure)
4. [Prerequisites](#prerequisites)
5. [Quick Start](#quick-start)
6. [Usage Reference](#usage-reference)
7. [Inspecting the Traffic](#inspecting-the-traffic)

---

## Architecture

```
 ┌───────────────────────────────────────────┐      ┌──────────────────┐
 │              root namespace                │      │   switch  (ns)   │
 │                                             │      │                  │
 │  CARLA_client_module.py                    │      │  Linux bridge    │
 │  └ sensors/camera.py                       │      │  br0             │
 │    (H.264 → MPEG-TS → AVTP, raw socket)    │      │  (forwards L2    │
 │          │                                 │      │   frames, no IP, │
 │        veth-s                              │      │   no STP)        │
 │          │                                 │      │                  │
 │          ▼                                 │      │  ┌────────────┐  │
 │     veth-s-cn                              │      │  │ veth-cn-sw │  │
 │          │                                 │      │  └─────┬──────┘  │
 │          ▼                                 │      │        │ br0     │
 │  corrupted_node.py                         │      │  ┌─────┴──────┐  │
 │  (forward untouched, or corrupt            │      │  │ veth-a-sw  │  │
 │   I-frames in flight — SIGUSR1 toggles;    │      │  └─────┬──────┘  │
 │   optional --display shows what it sends)  │      │        │         │
 │          │                                 │      │        │         │
 │          ▼                                 │      │        │         │
 │       veth-cn ──────────────────────────────┼──────┼────────┘         │
 │                                             │      │                  │
 │  camera_autopilot.py                       │      │                  │
 │  (decodes the stream, lane detection,      │      │                  │
 │   sends controls on CAN)                   │      │                  │
 │        veth-a ◄─────────────────────────────┼──────┼──────────────────┘
 │          │                                 │      │
 │        vcan0 ──► CARLA                     │      │
 └───────────────────────────────────────────┘      └──────────────────┘

 EtherType: 0x22F0 (AVTP)   ·   Pure Layer 2   ·   No IP addresses
```

| Namespace | Role | Interfaces |
|---|---|---|
| root (host) | Camera sender, in-line corrupted node, camera autopilot | `veth-s`, `veth-s-cn`, `veth-cn`, `veth-a`, `vcan0` |
| `switch` | Bridges traffic between the corrupted node and the autopilot | `veth-cn-sw`, `veth-a-sw`, `br0` |
| `sender` | Created by `setup.sh`; left empty once `veth-s` is moved to the host | — |

The nodes are connected by **veth (virtual Ethernet) pairs** — a Linux
primitive that works like a patch cable: anything written into one end comes
out the other, and nothing comes out unless something is actively listening
and re-sending on the other end. A veth pair is always exactly **two**
interfaces, nothing more; a bridge like `br0` is the thing that can have many
ports.

### Why there are two separate veth pairs around the corrupted node

This is the part that's easy to misread from the diagram: `veth-s-cn` and
`veth-cn` are **two different pairs**, not one interface with two names.

- **`veth-s` ↔ `veth-s-cn`** is the pair between the camera and the
  corrupted node. The camera's raw socket sends on `veth-s`; whatever it
  sends comes out the other end, `veth-s-cn`, which is where
  `corrupted_node.py` has its *receiving* socket bound.
- **`veth-cn` ↔ `veth-cn-sw`** is a completely separate pair, between the
  corrupted node and the switch. `corrupted_node.py` has a second,
  *sending* socket bound to `veth-cn`; whatever it sends there comes out
  `veth-cn-sw`, which is plugged into `br0` as a bridge port.

`corrupted_node.py` therefore has two sockets open at once — one on each
pair — and its whole job is to shuttle frames from the first pair to the
second, deciding frame by frame whether to alter them first. This is exactly
how a real in-line network tap or "bump in the wire" device works: it needs
one interface facing upstream (the camera) and a *different* interface facing
downstream (the switch), because a single interface can't simultaneously be
"the thing the camera talks to" and "a port on the bridge" — if it tried to
be both, the camera's frames would reach the bridge directly, with nothing in
between to intercept them.

Put differently: **`veth-s` never touches `br0` at all.** The only way for a
frame to get from the camera to the switch is to be read on `veth-s-cn` and
explicitly re-sent on `veth-cn` by `corrupted_node.py`'s own code. That's what
makes it "in-line" rather than a passive tap — there is no wire the camera's
traffic could take that bypasses it.

Two more details explain the layout:

- **Why the sender and the autopilot live in the root namespace.** The camera
  runs inside the CARLA client, which needs the CARLA server on `127.0.0.1`.
  The autopilot needs `vcan0` to send controls and the same server for
  waypoint queries. `1_up_environment.sh` therefore moves `veth-s` out of the
  `sender` namespace into the host, and `setup.sh` leaves `veth-s-cn`,
  `veth-cn` and `veth-a` in the host from the start, so `corrupted_node.py`
  and `camera_autopilot.py` can reach them too.
- **Why any future node would see the same stream.** The stream is sent to
  the AVTP multicast MAC `91:e0:f0:00:fe:00`, so the bridge floods every
  frame it receives on `veth-cn-sw` to all of its other ports. Today that's
  only `veth-a-sw`; plugging in another port later gets the exact same copy
  with no change to `corrupted_node.py`.

No IP addresses are assigned anywhere. AVTP is a **Layer-2 protocol**
(EtherType `0x22F0`) and travels directly inside Ethernet frames.

---

## How It Works

### 1. Packet format (`avtp.py`)

The stream uses AVTP **subtype `0x00`** (IEC 61883/IIDC) carrying MPEG-TS as
defined by **IEC 61883-4**. Each Ethernet frame is laid out as:

```
┌──────────┬────────────────────┬────────────┬──────────────────────────────┐
│ Ethernet │ AVTP stream header │ CIP header │ 2 × source packet            │
│  14 B    │       24 B         │    8 B     │ 2 × (4 B SPH + 188 B TS)     │
└──────────┴────────────────────┴────────────┴──────────────────────────────┘
  offset 0        14                 38          46 (first TS sync byte at 50)

Total: 430 bytes per frame
```

Key fields:

- **`subtype`** `0x00` — IEC 61883/IIDC format
- **`sequence_num`** (byte 16 of the frame) — per-stream packet counter,
  wraps at 255; the corrupted node uses it to count lost packets on its
  receiving side
- **`stream_id`** — 64-bit stream identifier (default `0xAABBCCDDEEFF0001`)
- **`stream_data_length`** `0x0188` — 392 bytes: CIP header (8) + payload (384)
- **CIP header** — marks the payload as MPEG-TS (`FMT = 0xA0`) and carries the
  **DBC** (data block counter), which advances by 16 per packet and restarts
  after 240
- **SPH** — a 4-byte source packet header (timestamp) in front of each
  188-byte TS packet, making 192-byte source packets

The library exposes four helpers:

| Function | Used by | Purpose |
|---|---|---|
| `fragment_mpegts_stream()` | camera | Packs 192-byte source packets into raw AVTP frames, two per frame, padding the last one with null TS packets |
| `parse_mpegts_stream_packet()` | corrupted node, autopilot | Finds the TS sync byte (`0x47`) and returns the 188-byte TS packets of a frame |
| `locate_ts_payload()` | corrupted node | Locates the TS payload inside a raw frame, without extracting it |
| `splice_ts_payload()` | corrupted node | Writes modified TS bytes back into a raw frame at the same offsets, so the frame that gets forwarded reflects the corruption |

### 2. Sender — the CARLA camera (`camera.py`)

```
CARLA RGB camera (960×400, 30 fps)
      │
      ▼
 PyAV / FFmpeg  ──►  H.264 (ultrafast, zerolatency, keyframe every 5 frames)
      │
      ▼
 MPEG-TS muxer  ──►  188-byte TS packets  ──►  + 4-byte SPH  =  192-byte blocks
      │
      ▼
 fragment_mpegts_stream()  ──►  raw AVTP frames
      │
      ▼
 AF_PACKET socket  ──►  veth-s  ──►  veth-s-cn  (corrupted_node.py — not br0 directly)
```

Each camera frame is encoded and sent as one tight burst of AVTP frames; the
next burst follows on the next camera tick (~33 ms). SPS/PPS headers are
repeated in the stream so a listener can join at any time. A keyframe produces
a much larger burst than a delta frame — large enough that the corrupted node
can tell keyframes apart from delta frames just by counting packets per burst.
`veth-s` only reaches `veth-s-cn`; it is never attached to `br0`.

### 3. Corrupted node — in-line attacker (`corrupted_node.py`)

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

It is always in the path between the camera and the switch, so it always has
to decide, frame by frame, whether to forward what it got or forward a
corrupted version of it:

- **Pass-through by default.** On startup it forwards every frame unchanged,
  so the environment behaves exactly like a clean network until the attack is
  switched on.
- **`SIGUSR1` toggles the attack live**, without restarting the process or
  interrupting the stream: `sudo kill -USR1 <pid>` flips corruption on, and
  flips it off again on the next signal. The PID is printed on startup and
  logged to `corrupted_node.log` by `1_up_environment.sh`.
- **`--corrupt` starts it already attacking**, if you don't want to send the
  signal by hand.
- Optional `--display` opens an `ffplay` window showing exactly what is being
  forwarded (clean or corrupted); optional `--output-dir` saves that same
  forwarded stream to a `.ts` file. Both reflect what leaves on `veth-cn`, not
  what arrived on `veth-s-cn`.
- It also tracks packets received, forwarded, corrupted, and lost, logging a
  summary line periodically and a full report on shutdown.

### 4. Camera autopilot (`camera_autopilot.py`)

```
veth-a
  │
  ▼
AF_PACKET socket (EtherType 0x22F0)
  │
  ▼
parse_mpegts_stream_packet()  ──►  pipe  ──►  PyAV (H.264 decode)
                                                  │
                                                  ▼
                                   lane detection (OpenCV: colour mask,
                                   Canny, Hough)  ──►  steer / throttle
                                                  │
                                                  ▼
                              collision / stuck state machine (DRIVE →
                              RECOVER → REORIENT)
                                                  │
                                                  ▼
                              CAN frames on vcan0  ──►  CARLA client
```

The autopilot is a network node of its own: it opens a raw socket on `veth-a`
and reads whatever the corrupted node forwarded to the switch — it has no way
to tell a clean frame from a corrupted one except by how well it decodes. It
replaces CARLA's built-in Traffic Manager — instead of privileged simulation
state, it decides from the image that actually arrived over the network.

- It is toggled with the **`K`** key in the CARLA client window. While
  disabled it keeps decoding but sends nothing on the bus.
- When no lane is visible it falls back to the next map waypoint, queried from
  the CARLA server.
- If `veth-a` does not exist yet or goes down, it keeps retrying; if only the
  decoder fails, it restarts the decoder on the same socket.
- Packet and loss counters are logged periodically.

---

## Project Structure

```
yes-carla-can/
├── 1_up_environment.sh       # Starts CARLA, the AVTP network, the CAN bus and all modules
├── 2_down_environment.sh     # Stops everything and removes the virtual networks
├── CARLA_client_module.py    # CARLA client (spawns the vehicle, camera and sensors)
├── camera_autopilot.py       # Camera-based autopilot (listens on veth-a)
├── corruption.py             # Burst-detection + corruption logic used by corrupted_node.py
├── sensors/
│   └── camera.py             # RGB camera + H.264/MPEG-TS encoder + AVTP sender
└── avtp_network/
    ├── setup.sh              # Namespaces, veth pairs and bridge: setup / teardown
    ├── avtp.py               # AVTP IEC 61883-4 packing and parsing helpers
    ├── corrupted_node.py     # In-line node: forwards clean, or corrupts in flight (toggle via SIGUSR1)
    └── README.md
```

---

## Prerequisites

- Linux (namespaces, veth and vcan require the Linux kernel)
- `iproute2` (`ip` command) — standard on most distros
- `ffmpeg` (provides `ffplay`) — for `corrupted_node.py --display`
- `tcpdump` — for the optional packet capture
- CARLA 0.9.15 and the project's Conda environment, with `av` (PyAV),
  `opencv-python`, `numpy`, `scapy`, `pygame` and the `carla` client
- `sudo` / root access — raw sockets and namespace setup need elevated
  privileges

---

## Quick Start

All commands are run from the project root.

**1. Bring the environment up**

```bash
./1_up_environment.sh            # optional: --map Town01 --vcan vcan0 --dbc data/carla.dbc
```

This starts CARLA, creates the AVTP network (`setup.sh --capture`), moves
`veth-s` to the host, creates the CAN buses, and starts `corrupted_node.py` in
pass-through mode — then pauses.

**2. Press ENTER in the first terminal**

The CARLA client, the vehicle controls module and the camera autopilot start.
The autopilot log is written to `camera_autopilot.log`.

**3. Press `K` in the CARLA client window** to hand control to the camera
autopilot (press again to take it back).

**4. Turn the attack on or off at any time**

```bash
sudo kill -USR1 $(pgrep -f corrupted_node.py)
```

The autopilot sees the effect on the very next I-frame.

**5. (Optional) Watch what's being forwarded**

`corrupted_node.py` is the only thing writing onto `veth-cn` — don't run a
second instance of it alongside the first, which would double-forward (and
possibly double-corrupt) every frame onto `br0`. To see the forwarded stream,
either start it with `--display` from the beginning (edit the call in
`1_up_environment.sh`, or run it by hand instead of letting the script start
it), or restart it with `--display` after tearing down and bringing the
environment back up.

```bash
xhost +local:sudo
sudo -E DISPLAY=$DISPLAY PYTHONPATH=. "$CONDA_PREFIX/bin/python" \
    avtp_network/corrupted_node.py -i veth-s-cn -o veth-cn --display
```

**6. Tear down**

```bash
./2_down_environment.sh
```

---

## Usage Reference

### `setup.sh`

```
sudo bash avtp_network/setup.sh [--capture] [--teardown]
```

| Flag | Description |
|---|---|
| *(none)* | Create the namespaces, the veth pairs (including the in-line `veth-s-cn`/`veth-cn` pair) and the bridge |
| `--capture` | Also start `tcpdump` on `br0`; write AVTP frames to a timestamped `.pcap` file |
| `--teardown` | Delete all namespaces and interfaces and stop any running capture |

### `corrupted_node.py`

```
sudo -E PYTHONPATH=. "$CONDA_PREFIX/bin/python" avtp_network/corrupted_node.py [options]
```

| Option | Default | Description |
|---|---|---|
| `--in-interface` / `-i` | `veth-s-cn` | Interface facing the sender — where frames are read from |
| `--out-interface` / `-o` | `veth-cn` | Interface facing the switch — where frames (clean or corrupted) are written to |
| `--corrupt` | off | Start with corruption already enabled, instead of pass-through |
| `--corrupt-mode` | `syncbyte` | Kind of alteration: `syncbyte`, `zero` or `bitflip` |
| `--corrupt-iframe-threshold` | `150` | Burst size (packets) from which a burst is treated as a keyframe |
| `--corrupt-gap-ms` | `4.0` | Gap between packets that marks the start of a new burst |
| `--display` | off | Show the forwarded stream (clean or corrupted) in `ffplay` |
| `--output-dir` | *(none)* | Save the forwarded stream as a timestamped `.ts` file |

While running, send `SIGUSR1` to the process to toggle corruption on or off
without restarting it:

```bash
sudo kill -USR1 <pid>
```

### `camera_autopilot.py`

```
sudo -E PYTHONPATH=. "$CONDA_PREFIX/bin/python" camera_autopilot.py [options]
```

| Option | Default | Description |
|---|---|---|
| `--interface` / `-i` | `veth-a` | Network interface connected to the switch |
| `--vcan` | `vcan0` | CAN interface used to send the controls |
| `--dbc` | `data/carla.dbc` | DBC file describing the CAN messages |
| `--host` / `--port` | `127.0.0.1` / `2000` | CARLA server, used only for waypoint queries |
| `--rolename` | `hero` | `role_name` of the ego vehicle |
| `--show-debug` | off | Continuously write the lane-detection frame to a `.jpg` file |
| `--debug-image-path` | `/tmp/camera_autopilot_debug.jpg` | Where that debug image is written |

---

## Inspecting the Traffic

### Live terminal view

```bash
sudo ip netns exec switch tcpdump -i br0 -e ether proto 0x22F0
```

This only shows what the corrupted node already forwarded onto `br0` — to see
what the camera actually sent before the node touched it, capture on
`veth-s-cn` instead (in the root namespace):

```bash
sudo tcpdump -i veth-s-cn -e ether proto 0x22F0
```

### Record to PCAP

`1_up_environment.sh` already starts the capture on `br0`. To do it by hand:

```bash
sudo bash avtp_network/setup.sh --capture
# ... run the environment ...
sudo bash avtp_network/setup.sh --teardown
# output: avtp_capture_<timestamp>.pcap
```

### Open in Wireshark

```bash
wireshark avtp_capture_<timestamp>.pcap
```

Wireshark has a built-in IEEE 1722 dissector. It decodes the IEC 61883
subtype, stream ID and sequence numbers directly from the capture file.

### Play a saved stream

```bash
ffplay forwarded_stream_<timestamp>.ts   # saved by corrupted_node.py --output-dir
```