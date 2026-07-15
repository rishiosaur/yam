"""Verify and record the encoder-device -> robot-joint mapping by wiggle test.

The wire contract says jointPositions[i] drives follower motor i+1, so the
publisher must know which encoder device sits at which physical joint. This
tool walks you through it: for each joint from the base (motor 1) up to the
wrist roll (motor 6), move ONLY that joint back and forth when prompted; the
device that moved the most is recorded for that slot. The trigger is checked
last and must match gripper_device. Results are written to calibration.json.

It also records a direction hint: move each joint in the follower's POSITIVE
direction first (if unsure, just be consistent and fix signs later while
watching the receiver against the real robot).

Usage:
    uv run python -m yam_tools.mapcheck --arm right
"""

from __future__ import annotations

import argparse
import json
import time

from yam_tools.calibrate import CALIBRATION_PATH, load_calibration, save_calibration
from yam_tools.stream import ARM_SIDES
from yam_tools.can_bus import list_adapters, open_bus
from yam_tools.probe import ENC_REPORT, parse_report
from yam_tools.stream import NUM_DEVICES, NUM_JOINTS

SETTLE_S = 0.4
CAPTURE_S = 3.0
MIN_SWING_COUNTS = 60  # ~5 degrees; below this the wiggle is considered not detected


def snapshot(bus, seconds: float) -> dict[int, list[int]]:
    """Collect streamed positions per device for `seconds`."""
    series: dict[int, list[int]] = {d: [] for d in range(NUM_DEVICES)}
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        msg = bus.recv(timeout=0.05)
        if msg and msg.is_rx and msg.arbitration_id == ENC_REPORT:
            r = parse_report(msg.data)
            if r is not None and r.device < NUM_DEVICES:
                series[r.device].append(r.position)
    return series


def main() -> None:
    parser = argparse.ArgumentParser(description="Wiggle-test the device->joint mapping")
    parser.add_argument("--arm", choices=ARM_SIDES, default="right")
    args = parser.parse_args()

    calibration = load_calibration()
    arm_cal = calibration["arms"][args.arm]
    adapters = [a for a in list_adapters() if a.serial == arm_cal["adapter_serial"]]
    if not adapters:
        raise SystemExit(f"adapter {arm_cal['adapter_serial']} ({args.arm} arm) not found on USB")

    joint_names = [
        "joint 1 / base yaw       (follower motor 1)",
        "joint 2 / shoulder pitch (follower motor 2)",
        "joint 3 / elbow pitch    (follower motor 3)",
        "joint 4 / wrist roll 1   (follower motor 4)",
        "joint 5 / wrist pitch    (follower motor 5)",
        "joint 6 / wrist roll 2   (follower motor 6)",
    ]

    bus = open_bus(adapters[0])
    mapping: list[int] = []
    directions: list[int] = []
    try:
        warmup = snapshot(bus, 0.5)
        if not any(warmup.values()):
            raise SystemExit("no encoder reports on the bus — power the arm and re-run the probe first")

        print("hold the arm still between prompts.\n")
        for i, name in enumerate(joint_names):
            input(f"[{i + 1}/6] press Enter, then move ONLY {name}\n        back and forth (positive direction first) for ~3s... ")
            time.sleep(SETTLE_S)
            series = snapshot(bus, CAPTURE_S)
            swings = {d: (max(s) - min(s)) if s else 0 for d, s in series.items()}
            best = max(swings, key=lambda d: swings[d])
            if swings[best] < MIN_SWING_COUNTS:
                raise SystemExit(f"no joint moved enough (best swing {swings[best]} counts) — re-run")
            if best in mapping:
                raise SystemExit(f"device {best} already assigned to joint {mapping.index(best) + 1} — re-run")
            s = series[best]
            first_move = s[len(s) // 4] - s[0] if len(s) > 4 else 0
            direction = 1 if first_move >= 0 else -1
            mapping.append(best)
            directions.append(direction)
            print(f"        -> device {best} (swing {swings[best]} counts, first move {'+' if direction > 0 else '-'})\n")

        remaining = [d for d in range(NUM_DEVICES) if d not in mapping]
        print(f"unassigned device(s): {remaining} — expecting the trigger encoder")
        input("squeeze and release the TRIGGER a few times after pressing Enter... ")
        time.sleep(SETTLE_S)
        series = snapshot(bus, CAPTURE_S)
        swings = {d: (max(s) - min(s)) if s else 0 for d, s in series.items()}
        trigger = max(swings, key=lambda d: swings[d])
        if trigger in mapping:
            raise SystemExit(f"trigger detected as device {trigger}, but that's already joint {mapping.index(trigger) + 1}")
        print(f"        -> trigger is device {trigger} (swing {swings[trigger]} counts)")
    finally:
        bus.shutdown()

    arm_cal["joint_devices"] = mapping
    arm_cal["gripper_device"] = trigger
    for slot, device in enumerate(mapping):
        arm_cal["directions"][device] = directions[slot]
    save_calibration(calibration)
    print(f"\nwrote {CALIBRATION_PATH} ({args.arm} arm)")
    print(f"joint_devices (motors 1-6): {mapping}")
    print(f"gripper_device: {trigger}")
    print("directions recorded from your wiggles — verify signs against the follower and flip in calibration.json if needed")


if __name__ == "__main__":
    main()
