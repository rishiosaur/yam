"""Per-arm calibration storage plus a CLI to capture the zero pose.

calibration.json (v2, bimanual) holds one block per arm side:

    {"arms": {"right": {...}, "left": {...}}}

A legacy single-arm (flat) file is migrated automatically: its values seed
BOTH arms (they're identical hardware) and each side keeps its default
adapter serial. Swap the two `adapter_serial` values if right/left are
physically reversed.

CLI usage (the handle's zero button is the usual way to zero; this exists for
bench use):
    uv run python -m yam_tools.calibrate --arm right
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from yam_tools.can_bus import list_adapters, open_bus
from yam_tools.probe import ENC_REPORT, parse_report
from yam_tools.stream import ARM_SIDES, GRIPPER_DEVICE, NUM_DEVICES

CALIBRATION_PATH = Path(__file__).resolve().parent.parent / "calibration.json"

DEFAULT_SERIALS = {
    "right": "004A0058594E501820313332",
    "left": "005C0051594E501820313332",
}
DEFAULT_GRIPPER_SPAN = -456  # sign sets trigger direction; magnitude ~0.7 rad of travel


def default_arm_calibration(side: str) -> dict:
    return {
        "adapter_serial": DEFAULT_SERIALS.get(side, ""),
        "offsets_counts": [0] * NUM_DEVICES,   # per DEVICE id 0-6
        "directions": [1] * NUM_DEVICES,       # per DEVICE id 0-6; flip to -1 if a joint reads backwards
        "joint_devices": list(range(6)),       # joint_devices[i] = device id feeding follower motor i+1 (1:1 in order)
        "locked_joints": [1],                  # 1-indexed follower motors pinned to zero (base is clamped)
        "gripper_device": GRIPPER_DEVICE,
        "gripper_span_counts": DEFAULT_GRIPPER_SPAN,
        "button_device": GRIPPER_DEVICE,       # device whose digital-inputs byte carries the handle buttons
        "zero_button_bit": 0,                  # handle button: capture current pose as zero
        "ptt_button_bit": 1,                   # push-to-talk: HOLD to transmit live (engage is clutch-rebased)
    }


def load_calibration() -> dict:
    calibration = {"arms": {side: default_arm_calibration(side) for side in ARM_SIDES}}
    if not CALIBRATION_PATH.exists():
        return calibration
    raw = json.loads(CALIBRATION_PATH.read_text())
    if "arms" in raw:
        for side in ARM_SIDES:
            stored = raw["arms"].get(side, {})
            calibration["arms"][side].update(
                {k: v for k, v in stored.items() if k in calibration["arms"][side]}
            )
    else:
        # Legacy flat single-arm file: seed both sides with it (identical arms);
        # unknown/obsolete keys (e.g. pause_button_bit) are dropped.
        for side in ARM_SIDES:
            calibration["arms"][side].update(
                {k: v for k, v in raw.items() if k in calibration["arms"][side] and k != "adapter_serial"}
            )
    return calibration


def save_calibration(calibration: dict) -> None:
    CALIBRATION_PATH.write_text(json.dumps(calibration, indent=2) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description="Capture current pose as zero for one arm")
    parser.add_argument("--arm", choices=ARM_SIDES, default="right")
    parser.add_argument("--seconds", type=float, default=1.0, help="averaging window")
    args = parser.parse_args()

    calibration = load_calibration()
    arm = calibration["arms"][args.arm]
    adapters = [a for a in list_adapters() if a.serial == arm["adapter_serial"]]
    if not adapters:
        raise SystemExit(f"adapter {arm['adapter_serial']} ({args.arm} arm) not found on USB")
    print(f"reading {args.arm} arm ({adapters[0]}) for {args.seconds:.1f}s — hold it still in the zero pose")

    sums: dict[int, int] = {}
    counts: dict[int, int] = {}
    bus = open_bus(adapters[0])
    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.05)
            if msg and msg.is_rx and msg.arbitration_id == ENC_REPORT:
                r = parse_report(msg.data)
                if r is not None:
                    sums[r.device] = sums.get(r.device, 0) + r.position
                    counts[r.device] = counts.get(r.device, 0) + 1
    finally:
        bus.shutdown()

    missing = [d for d in range(NUM_DEVICES) if d not in counts]
    if missing:
        raise SystemExit(f"devices {missing} sent no reports — is the arm streaming? (run the probe)")

    arm["offsets_counts"] = [round(sums[d] / counts[d]) for d in range(NUM_DEVICES)]
    save_calibration(calibration)
    print(f"wrote {CALIBRATION_PATH}")
    print(f"{args.arm} offsets: {arm['offsets_counts']}")


if __name__ == "__main__":
    main()
