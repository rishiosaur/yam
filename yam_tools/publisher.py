"""Bimanual teleop publisher: owns both arms' CAN buses, consumes their 200 Hz
encoder streams, and sends one capnp LeaderState (right + left ArmState) per
UDP datagram to every subscribed receiver (latest-wins, see yam_tools.stream).

Receivers subscribe by sending MAGIC_SUB to this host's UDP port and keep the
subscription alive by re-sending it at least once per second.

Push-to-talk with clutch (per arm, inputs bit `ptt_button_bit`):
- Released (resting state): the arm broadcasts its latched hold pose with
  `paused` set and zero velocities.
- Pressed: transmission goes live, REBASED so the commanded pose continues
  exactly from the hold pose — engaging never makes the follower jump. Move
  the leader, release, reposition, press again: deltas accumulate like a
  mouse being lifted off the desk.
- The gripper is absolute (trigger position maps directly to 0..1), gated by
  the same button.

Zero button (inputs bit `zero_button_bit`): captures the current pose as zero
for THAT arm, persists it, and clears any accumulated clutch offset. The
follower sees all targets step to zero — only zero while it's disengaged.

If an arm's adapter is missing its ArmState has present=false. If encoders
stop free-streaming, a broadcast report request is polled as fallback.

Usage:
    uv run python -m yam_tools.publisher                 # both arms, port 41999
    uv run python -m yam_tools.publisher --trigger-only  # bench: joints pinned, trigger->gripper
"""

from __future__ import annotations

import argparse
import faulthandler
import select
import socket
import time

import can

from yam_tools.calibrate import load_calibration, save_calibration
from yam_tools.can_bus import list_adapters, open_bus
from yam_tools.fk import quat_conj, quat_mul, quat_normalize
from yam_tools.probe import ALL_DEVICES, ENC_EVENT, ENC_REPORT, ENC_REQ, REQ_REPORT, parse_report
from yam_tools.stream import (
    ARM_SIDES,
    COUNTS_TO_RAD,
    MAGIC_BYE,
    MAGIC_SUB,
    NUM_DEVICES,
    NUM_JOINTS,
    STALE_AFTER_S,
    SUB_TIMEOUT_S,
    UDP_PORT,
    teleop,
)

faulthandler.enable()  # SIGABRT and friends dump the stack — invaluable for USB-layer hangs

STATUS_EVERY_S = 5.0
POLL_EVERY_S = 0.5  # fallback poll cadence when encoders aren't free-streaming
ZERO_DEBOUNCE_S = 1.0
MAX_FRAMES_PER_ARM_PER_CYCLE = 40
ADAPTER_SCAN_S = 2.0  # hot-plug: how often to look for missing/returned adapters
LOST_AFTER_SILENT_S = 5.0  # a silent bus whose adapter left USB is declared lost


class Arm:
    def __init__(self, side: str, cal: dict, trigger_only: bool) -> None:
        self.side = side
        self.cal = cal
        self.trigger_only = trigger_only
        self.bus: can.BusABC | None = None
        self.counts = [0] * NUM_DEVICES
        self.vel_counts = [0] * NUM_DEVICES
        self.inputs = [0] * NUM_DEVICES
        self.last_seen = [0.0] * NUM_DEVICES
        self.gripper_device: int = cal["gripper_device"]
        self.button_device: int = cal["button_device"]
        self.live = False  # push-to-talk held
        self.held_cmd = [0.0] * NUM_JOINTS  # joint telemetry broadcast while not live
        self.held_grip = 0.0
        # Task-space command accumulator: cmd_* is what goes on the wire in
        # eePos/eeQuat. target_* is the latched base it grows from; engage_*
        # is the measured pose reference captured at PTT press.
        self.target_pos: list[float] | None = None
        self.target_quat: list[float] | None = None
        self.cmd_pos: list[float] | None = None
        self.cmd_quat: list[float] | None = None
        self.engage_pos: list[float] | None = None
        self.engage_quat: list[float] | None = None
        self.prev_inputs = [0] * NUM_DEVICES
        self.last_zero = 0.0
        self.last_poll = 0.0
        self.polling = False

    @property
    def present(self) -> bool:
        return self.bus is not None

    def tag(self) -> str:
        return f"[{self.side}]"

    def newest(self) -> float:
        return max(self.last_seen)

    def fresh(self, now: float) -> bool:
        return now - self.newest() < STALE_AFTER_S

    def on_frame(self, msg: can.Message, now: float) -> None:
        r = parse_report(msg.data)
        if r is not None and 0 <= r.device < NUM_DEVICES:
            self.counts[r.device] = r.position
            self.vel_counts[r.device] = r.velocity
            self.inputs[r.device] = r.inputs
            self.last_seen[r.device] = now

    def raw_joint_cmds(self) -> list[float]:
        """Calibrated joint angles (radians), before the clutch offset."""
        offsets = self.cal["offsets_counts"]
        directions = self.cal["directions"]
        locked = set(self.cal["locked_joints"])
        cmds = []
        for i in range(NUM_JOINTS):
            d = self.cal["joint_devices"][i]
            if self.trigger_only or (i + 1) in locked:
                cmds.append(0.0)
            else:
                cmds.append((self.counts[d] - offsets[d]) * directions[d] * COUNTS_TO_RAD)
        return cmds

    def raw_gripper(self) -> float:
        g = self.gripper_device
        span = self.cal["gripper_span_counts"] or 1
        return min(1.0, max(0.0, (self.counts[g] - self.cal["offsets_counts"][g]) / span))


def measured_pose(arm: Arm, fk) -> tuple[list[float], list[float]]:
    return fk.grasp_pose(arm.raw_joint_cmds())


def update_target(arm: Arm, fk) -> None:
    """Advance the task-space accumulator. Translation and rotation deltas of
    the measured hand pose (since engage) are tracked SEPARATELY and applied
    to the latched target: pure hand translation moves only cmd_pos, pure
    hand rotation moves only cmd_quat."""
    if fk is None or arm.target_pos is None:
        return
    if not (arm.live and arm.engage_pos is not None):
        arm.cmd_pos = list(arm.target_pos)
        arm.cmd_quat = list(arm.target_quat)
        return
    live_pos, live_quat = measured_pose(arm, fk)
    arm.cmd_pos = [t + (l - e) for t, l, e in zip(arm.target_pos, live_pos, arm.engage_pos)]
    delta_q = quat_mul(live_quat, quat_conj(arm.engage_quat))
    arm.cmd_quat = quat_normalize(quat_mul(delta_q, arm.target_quat))


def zero_joint_display(arm: Arm, calibration: dict, include_gripper: bool) -> None:
    """Capture joint offsets so the joint telemetry/gauges read zero."""
    offsets = arm.cal["offsets_counts"]
    for i in range(NUM_JOINTS):
        d = arm.cal["joint_devices"][i]
        offsets[d] = arm.counts[d]
    if include_gripper:
        offsets[arm.gripper_device] = arm.counts[arm.gripper_device]
    arm.held_cmd = [0.0] * NUM_JOINTS
    if not arm.live:
        arm.held_grip = arm.raw_gripper()
    save_calibration(calibration)


def handle_buttons(arm: Arm, calibration: dict, now: float, fk) -> None:
    """Per-arm zero button (rising edge) and push-to-talk clutch (level).

    ZERO BUTTON: task-space zero — the command target resets to the HOME
    pose (Δee = 0, identity rotation) and joint offsets are captured so the
    gauges/trigger read zero too. The follower steps to home through its
    slew limiter.

    PTT: Cartesian clutch — on engage the measured hand pose becomes the
    delta reference and the command CONTINUES from the latched target point
    (no jump). Translate, release, reposition, engage: the next translation
    moves the arm from that point. Trigger zero is never touched by PTT.

    The handle buttons live in the digital-inputs byte of `button_device`.
    Input transitions on EVERY device are logged so a mis-configured
    button_device is immediately visible.
    """
    zero_bit = 1 << arm.cal["zero_button_bit"]
    ptt_bit = 1 << arm.cal["ptt_button_bit"]

    rising = 0
    for d in range(NUM_DEVICES):
        if arm.inputs[d] != arm.prev_inputs[d]:
            print(f"{arm.tag()} dev{d} inputs: 0b{arm.prev_inputs[d]:02b} -> 0b{arm.inputs[d]:02b}"
                  + ("" if d == arm.button_device else "  (not the configured button_device!)"))
            if d == arm.button_device:
                rising = arm.inputs[d] & ~arm.prev_inputs[d]
            arm.prev_inputs[d] = arm.inputs[d]

    if rising & zero_bit and now - arm.last_zero > ZERO_DEBOUNCE_S:
        arm.last_zero = now
        zero_joint_display(arm, calibration, include_gripper=True)
        if fk is not None:
            arm.target_pos, arm.target_quat = fk.grasp_pose([0.0] * NUM_JOINTS)
            if arm.live:  # re-reference so motion continues smoothly from home
                arm.engage_pos, arm.engage_quat = measured_pose(arm, fk)
        print(f"{arm.tag()} ZEROED (zero button): target reset to home, joint display zeroed (saved)")

    ptt_held = bool(arm.inputs[arm.button_device] & ptt_bit)
    if ptt_held and not arm.live:
        if arm.fresh(now):
            if fk is not None:
                arm.engage_pos, arm.engage_quat = measured_pose(arm, fk)
            arm.live = True
            print(f"{arm.tag()} LIVE — clutch engaged, continuing from latched point")
        # else: no fresh data to reference against; stay holding
    elif not ptt_held and arm.live:
        if arm.cmd_pos is not None:
            arm.target_pos = list(arm.cmd_pos)
            arm.target_quat = list(arm.cmd_quat)
        arm.engage_pos = arm.engage_quat = None
        arm.held_cmd = arm.raw_joint_cmds()
        arm.held_grip = arm.raw_gripper()
        arm.live = False
        print(f"{arm.tag()} HOLDING (push-to-talk released, target latched)")


def fill_arm(builder, arm: Arm, now: float, fk, send_quat: bool) -> None:
    builder.present = arm.present
    builder.paused = not arm.live

    positions = builder.init("jointPositions", NUM_JOINTS)
    velocities = builder.init("jointVelocities", NUM_JOINTS)
    stale = builder.init("jointStale", NUM_JOINTS)
    devices = builder.init("jointDevices", NUM_JOINTS)
    locked = set(arm.cal["locked_joints"])
    directions = arm.cal["directions"]
    live_cmds = arm.raw_joint_cmds() if arm.live else arm.held_cmd
    for i in range(NUM_JOINTS):
        d = arm.cal["joint_devices"][i]
        devices[i] = d
        pinned = arm.trigger_only or (i + 1) in locked
        positions[i] = 0.0 if pinned else live_cmds[i]
        if arm.live and not pinned:
            velocities[i] = arm.vel_counts[d] * directions[d] * COUNTS_TO_RAD
            stale[i] = (now - arm.last_seen[d]) > STALE_AFTER_S
        else:
            # Holding or pinned: deliberate targets, never stale.
            velocities[i] = 0.0
            stale[i] = False
    # An absent arm reports everything stale so nobody tracks zeros.
    if not arm.present:
        for i in range(NUM_JOINTS):
            stale[i] = True

    builder.gripper = arm.raw_gripper() if arm.live else arm.held_grip
    builder.gripperStale = (
        True if not arm.present else ((now - arm.last_seen[arm.gripper_device]) > STALE_AFTER_S if arm.live else False)
    )
    builder.buttons = arm.inputs[arm.button_device]

    raw = builder.init("rawCounts", NUM_DEVICES)
    raw_inputs = builder.init("rawInputs", NUM_DEVICES)
    for d in range(NUM_DEVICES):
        raw[d] = arm.counts[d]
        raw_inputs[d] = arm.inputs[d]

    # Cartesian command: the task-space accumulator (authoritative for IK
    # mode). NOTE: once the clutch has been used, this intentionally diverges
    # from FK(jointPositions) — joints are telemetry, eePos/eeQuat command.
    if arm.present and arm.cmd_pos is not None:
        builder.eeValid = True
        ee = builder.init("eePos", 3)
        for i in range(3):
            ee[i] = arm.cmd_pos[i]
        q = builder.init("eeQuat", 4)
        for i in range(4):
            q[i] = arm.cmd_quat[i]
        builder.eeOrientationPinned = send_quat
    else:
        builder.eeValid = False


def build_sample(arms: dict[str, Arm], seq: int, now: float, fk, send_quat: bool) -> bytes:
    msg = teleop.LeaderState.new_message()
    msg.seq = seq % (1 << 32)
    msg.tMonoUs = int(now * 1e6)
    msg.tWall = time.time()
    for side in ARM_SIDES:
        fill_arm(getattr(msg, side), arms[side], now, fk, send_quat)
    return msg.to_bytes()


def main() -> None:
    parser = argparse.ArgumentParser(description="Stream both leader arms over UDP")
    parser.add_argument("--port", type=int, default=UDP_PORT)
    parser.add_argument("--rate", type=float, default=200.0, help="publish rate, Hz")
    parser.add_argument(
        "--trigger-only",
        action="store_true",
        help="bench rig: pin all joints to home, trigger -> gripper (auto-detects the trigger device)",
    )
    parser.add_argument(
        "--ee-quat",
        action="store_true",
        help="set eeOrientationPinned so receiver IK pins orientation (eeQuat itself is always streamed; default: position-only, wrist floats)",
    )
    args = parser.parse_args()

    calibration = load_calibration()
    arms: dict[str, Arm] = {
        side: Arm(side, calibration["arms"][side], args.trigger_only) for side in ARM_SIDES
    }

    attach_errors: dict[str, str] = {}

    def try_attach(arm: Arm) -> None:
        """One quick attach attempt; silent when the adapter simply isn't there."""
        available = {a.serial: a for a in list_adapters()}
        serial = arm.cal["adapter_serial"]
        if serial not in available:
            attach_errors.pop(arm.side, None)
            return
        try:
            arm.bus = open_bus(available[serial], attempts=1)
            attach_errors.pop(arm.side, None)
            print(f"{arm.tag()} adapter {serial} attached")
        except Exception as exc:  # busy/flaky: retried next scan
            reason = str(exc)
            if attach_errors.get(arm.side) != reason:
                attach_errors[arm.side] = reason
                print(f"{arm.tag()} adapter {serial} present but not openable yet ({reason})")

    for arm in arms.values():
        try_attach(arm)
        if not arm.present:
            print(f"{arm.tag()} adapter {arm.cal['adapter_serial']} not available — will hot-plug when it appears")

    try:
        from yam_tools.fk import GraspSiteFK

        fk = GraspSiteFK()
        home = fk.grasp_pose([0.0] * NUM_JOINTS)
        for arm in arms.values():
            arm.target_pos, arm.target_quat = list(home[0]), list(home[1])
            arm.cmd_pos, arm.cmd_quat = list(home[0]), list(home[1])
        print("FK model loaded — streaming task-space grasp_site targets in eePos/eeQuat"
              + (" (orientation PINNED)" if args.ee_quat else " (position-only IK)"))
    except Exception as exc:
        fk = None
        print(f"WARNING: FK unavailable ({exc}) — eeValid will be false; receiver IK mode won't work")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.setblocking(False)

    print(f"listening for subscribers on udp/{args.port}")
    print("push-to-talk: HOLD to transmit (pose re-zeroes on engage); zero button: full re-zero incl. trigger")
    print("adapters hot-plug: arms attach/detach automatically as their CANables appear on USB")
    if args.trigger_only:
        print("TRIGGER-ONLY test mode: all joints pinned to home")

    subscribers: dict[tuple[str, int], float] = {}
    seq = 0
    sent = 0
    cycle = 0
    tick = 1.0 / args.rate
    next_pub = time.monotonic()
    next_status = time.monotonic() + STATUS_EVERY_S
    next_scan = time.monotonic() + ADAPTER_SCAN_S

    try:
        while True:
            # Drain CAN on every present arm. Empty reads cost ~1 ms each,
            # which doubles as loop pacing; timeouts stay >=1 ms (sub-ms
            # values round to 0 = infinite in libusb, see can_bus.py).
            # A silent (polled-mode) bus is only read every 5th cycle so a
            # dead arm doesn't tax the live one's publish rate.
            cycle += 1
            if not any(arm.bus is not None for arm in arms.values()):
                time.sleep(0.002)  # nothing to read; don't spin
            for arm in arms.values():
                if arm.bus is None or (arm.polling and cycle % 5):
                    continue
                for _ in range(MAX_FRAMES_PER_ARM_PER_CYCLE):
                    # A due publish outranks further draining — unread frames
                    # just wait in the adapter FIFO for the next cycle.
                    if time.monotonic() >= next_pub:
                        break
                    msg = arm.bus.recv(timeout=0.001)
                    if msg is None:
                        break
                    if msg.is_rx and not msg.is_error_frame and msg.arbitration_id in (ENC_REPORT, ENC_EVENT):
                        arm.on_frame(msg, time.monotonic())
            now = time.monotonic()

            # Subscriber management.
            while True:
                readable, _, _ = select.select([sock], [], [], 0)
                if not readable:
                    break
                data, addr = sock.recvfrom(64)
                if data.startswith(MAGIC_SUB):
                    if addr not in subscribers:
                        print(f"subscriber joined: {addr[0]}:{addr[1]}")
                    subscribers[addr] = now
                elif data.startswith(MAGIC_BYE) and addr in subscribers:
                    del subscribers[addr]
                    print(f"subscriber left: {addr[0]}:{addr[1]}")

            if now < next_pub:
                continue
            next_pub += tick
            if now - next_pub > 1.0:  # fell far behind (e.g. laptop slept); resync
                next_pub = now + tick

            # Hot-plug scan: attach missing adapters; detach ones that left USB.
            if now >= next_scan:
                next_scan = now + ADAPTER_SCAN_S
                on_usb = None
                for arm in arms.values():
                    if arm.bus is None:
                        try_attach(arm)
                    elif now - arm.newest() > LOST_AFTER_SILENT_S:
                        if on_usb is None:
                            on_usb = {a.serial for a in list_adapters()}
                        if arm.cal["adapter_serial"] not in on_usb:
                            try:
                                arm.bus.shutdown()
                            except Exception:
                                pass
                            arm.bus = None
                            arm.polling = False
                            print(f"{arm.tag()} adapter left USB — arm absent until it returns")

            for arm in arms.values():
                if not arm.present:
                    continue
                # Fallback poll if this arm's encoders aren't free-streaming.
                if not arm.fresh(now) and now - arm.newest() > 0.5:
                    if not arm.polling:
                        print(f"{arm.tag()} no streamed reports — switching to polled mode")
                        arm.polling = True
                    if now - arm.last_poll >= POLL_EVERY_S:
                        arm.last_poll = now
                        try:
                            arm.bus.send(
                                can.Message(arbitration_id=ENC_REQ, data=[ALL_DEVICES, REQ_REPORT], is_extended_id=False)
                            )
                        except can.CanError:
                            pass
                elif arm.polling and arm.fresh(now):
                    print(f"{arm.tag()} streamed reports are back")
                    arm.polling = False

                if args.trigger_only:
                    seen = [d for d in range(NUM_DEVICES) if arm.last_seen[d] > 0.0]
                    if len(seen) == 1 and seen[0] != arm.gripper_device:
                        arm.gripper_device = seen[0]
                        print(f"{arm.tag()} trigger auto-detected as device {arm.gripper_device}")
                    elif len(seen) > 1 and arm.gripper_device != arm.cal["gripper_device"]:
                        arm.gripper_device = arm.cal["gripper_device"]
                        print(f"{arm.tag()} multiple devices alive — using calibrated gripper device {arm.gripper_device}")

                handle_buttons(arm, calibration, now, fk)
                update_target(arm, fk)

            for addr, last in list(subscribers.items()):
                if now - last > SUB_TIMEOUT_S:
                    del subscribers[addr]
                    print(f"subscriber timed out: {addr[0]}:{addr[1]}")
            if subscribers:
                payload = build_sample(arms, seq, now, fk, args.ee_quat)
                for addr in subscribers:
                    try:
                        sock.sendto(payload, addr)
                    except OSError:
                        pass
                sent += 1
            seq += 1

            if now >= next_status:
                next_status = now + STATUS_EVERY_S
                parts = []
                for side in ARM_SIDES:
                    arm = arms[side]
                    if not arm.present:
                        parts.append(f"{side}: absent")
                        continue
                    fresh = sum(1 for t in arm.last_seen if now - t < STALE_AFTER_S)
                    parts.append(f"{side}: {'LIVE' if arm.live else 'holding'} {fresh}/{NUM_DEVICES}")
                print(f"[status] {' | '.join(parts)}  subscribers {len(subscribers)}  published {sent / STATUS_EVERY_S:.0f}/s  seq {seq}")
                sent = 0
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        for arm in arms.values():
            if arm.bus is not None:
                arm.bus.shutdown()
        sock.close()


if __name__ == "__main__":
    main()
