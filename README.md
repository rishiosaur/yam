# yam

Tooling for a pair of I2RT YAM **leader arms** — passive kinematic arms whose
joints are ioheart CAN encoders (no motors) — read from macOS through two
CANable 2 (`gs_usb` / candleLight-style) USB-to-CAN adapters.

## Setup

Requires [uv](https://docs.astral.sh/uv/) and Homebrew `libusb` (`brew install libusb`).

```sh
uv sync
```

The vendor SDK is kept as a reference clone (gitignored):

```sh
git clone --depth 1 https://github.com/i2rt-robotics/i2rt vendor/i2rt
```

## Tools

```sh
uv run python -m yam_tools.probe      # who's on each bus: encoder devices, fw, live positions
uv run python -m yam_tools.probe --no-ping --listen 5   # passive sniff only
uv run python -m yam_tools.probe --motors               # also sweep DM motor ids (follower arms)
uv run python -m yam_tools.monitor 005C                 # live ACK-rate meter for hardware debugging
uv run python -m yam_tools.selftest   # adapter loopback self-test (inconclusive on this fw, see notes)
```

## Teleop streaming

Both leader arms stream robot-ordered joint state in one UDP datagram
(Cap'n Proto `proto/teleop.capnp` v2: `LeaderState{right, left}`,
latest-wins, ~200 Hz, single port). `HANDOFF.md` is the complete
receiver-side integration doc — paste it to whoever (or whatever Claude)
builds the follower controller. Arm↔adapter assignment lives in
`calibration.json` (`arms.right.adapter_serial` / `arms.left.adapter_serial`
— swap the two values if the sides are physically reversed).

```sh
uv run python -m yam_tools.up             # one command: publisher (bg, logs to publisher.log) + TUI (fg)
uv run python -m yam_tools.calibrate --arm right      # bench zeroing (the handle button is the usual way)
uv run python -m yam_tools.mapcheck --arm right       # optional wiggle-test to verify device->joint mapping
uv run python -m yam_tools.publisher      # both arms on udp/41999 (this host: akatosh / 100.90.200.28)
uv run python -m yam_tools.publisher --trigger-only   # bench mode: only triggers wired -> grippers; joints pinned
uv run python -m yam_tools.receiver akatosh   # reference client, run from any tailnet box
uv run python -m yam_tools.tui                # live TUI: right arm on top, left below, stream log at right
```

Handle buttons (per arm): bit 0 zeros in TASK space — the command target
resets to the home pose (Δ = 0 / identity) and the joint gauges + trigger
re-zero (press with trigger open); bit 1 is push-to-talk with a
**task-space clutch** — while HELD, your hand's translation and rotation
deltas (tracked separately) are applied to the latched target; release
latches, reposition, engage again and the target continues from that point.
Engage never steps the target. `eePos`/`eeQuat` carry the accumulated target
(authoritative for IK mode); `jointPositions` become measured telemetry once
the clutch is used. Released = `paused` on the wire, TUI shows ⏸ HOLDING.

The publisher hot-plugs: it starts with zero, one, or two adapters connected,
scans USB every 2 s, attaches arms as their CANables appear, and detaches
(arm `present=false`) when one leaves USB — no restarts needed.

Wire contract (per arm): `jointPositions[i]` ↔ that follower's motor `i+1`
(devices map 1:1 in order); `gripper` 0..1 ↔ motor 7 (absolute, not
clutched); **motor 1 is pinned to zero** because the leader bases are clamped
(`locked_joints`). `present=false` = adapter unplugged, ignore that arm.
Stale flags mark joints whose encoder went silent (>100 ms) — receivers hold,
not track. Subscribe by sending `YAMTELEOP1 SUB` to the port; keepalive ≥1/s.

For receiver-side IK the stream also carries `eeValid`/`eePos`(/`eeQuat`
with `--ee-quat`): the grasp_site position in the arm base frame (metres),
computed by FK (`yam_tools/fk.py`, vendor MuJoCo model of YAM+linear_4310)
from the exact joint vector being streamed — so joint mode and IK mode always
agree, clutch and hold included.

The probe is read-only: it broadcasts a version request to enumerate encoder
devices, then a report request for live position/velocity/buttons per joint.
If the encoders are configured to stream (report frequency > 0) their reports
also show up in the passive-listen phase.

## Encoder protocol (ioheart, from `vendor/i2rt` `encoder_manager.py`)

- 1 Mbps classic CAN. All encoders share fixed arbitration ids; the device
  number lives in the payload (byte 0, `0xFF` = broadcast):
  - `0x50E` requests; command replies return here with `cmd | 0x80`
  - `0x50F` encoder reports: `>BhhB` = device, position, velocity, inputs
  - `0x510` button/digital-input events
  - `0x511` joystick reports (fw ≥ 2.3.0)
- Position/velocity are int16 big-endian encoder counts, 4096 counts/rev.
- Useful request commands: `0x02` get report, `0x03` get version, `0x00` set
  zero position, `0x01` set report frequency (0 = passive/polled).
- The vendor CLI for config/zeroing/flashing lives at
  `vendor/i2rt/i2rt/utils/encoder_manager.py` (SocketCAN-oriented; on macOS
  use our `yam_tools.can_bus.open_bus` to get a bus).

## Hardware notes (macOS + CANable 2)

- These adapters are raw USB devices (VID `0x1D50`, PID `0x606F`) — no
  `/dev/cu.*` port and no SocketCAN on macOS. python-can's `gs_usb` backend
  over pyusb/libusb is used instead.
- Adapter serials: `004A0058594E501820313332` and `005C0051594E501820313332`.
  Always select adapters by serial: opening a bus resets the device, which
  makes macOS assign it a **new USB address** (see `yam_tools.can_bus.open_bus`
  rescan/retry logic).
- The CANable 2 firmware reports a 170 MHz CAN clock. The `gs_usb` package's
  `set_bitrate()` only has 48/80 MHz tables and silently does nothing —
  python-can's `BitTiming.from_sample_point` handles it correctly
  (1 Mbps = brp 10 / tseg1 14 / tseg2 2).
- **Echo ≠ ACK on this firmware.** A TX echo is emitted when a frame lands in
  one of the STM32's 3 hardware TX mailboxes, not when it is ACKed on-wire: a
  dead bus still echoes the first ~3 sends, then goes silent. Judge bus health
  only with sustained echoes (`probe.bus_alive()`), or watch the rolling rate
  in `yam_tools.monitor` — live buses hold ~100%, dead ones decay to 0 after
  the initial mailbox spike.
- `yam_tools.can_bus` monkeypatches `GsUsb.start()` to replace its USB device
  reset with a CAN MODE_RESET control transfer. The stock reset re-enumerates
  the device mid-open on macOS (new address, stale handle → flaky
  "Access denied" / "Entity not found").
- `yam_tools.can_bus` also clamps python-can gs_usb receive timeouts to ≥1 ms:
  python-can rounds the timeout to whole milliseconds and libusb treats 0 as
  *infinite*, so any sub-0.5 ms timeout (which python-can's own recv() retry
  loop generates internally) hangs forever on a silent bus.
- This firmware advertises loopback mode (features `0xf3`) but loopback
  frames never come back, so a selftest FAIL is inconclusive.
