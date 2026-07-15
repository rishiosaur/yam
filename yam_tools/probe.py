"""Probe YAM leader arms (chains of ioheart passive joint encoders) attached
via gs_usb CAN adapters, and report what's on each bus.

Per adapter this reports: passive bus traffic (encoders stream on 0x50F when
their report frequency is nonzero), the encoder devices found via a broadcast
version request, and each device's live position/velocity/button state via a
broadcast report request. Everything sent is a read request — nothing is
configured or moved.

Encoder protocol (vendor/i2rt, i2rt/utils/encoder_manager.py): all encoders
share fixed arbitration ids — requests go to 0x50E with the device number as
the first payload byte (0xFF broadcasts), replies to non-report commands come
back on 0x50E with cmd|0x80, reports arrive on 0x50F, button events on 0x510,
joystick reports on 0x511. Position is int16 big-endian encoder counts,
4096 counts per revolution.

Usage:
    uv run python -m yam_tools.probe            # full probe, both adapters
    uv run python -m yam_tools.probe --listen 5 # passive sniff only, 5 s
    uv run python -m yam_tools.probe --motors   # also sweep DM motor ids 1-7
"""

from __future__ import annotations

import argparse
import math
import struct
import time
from dataclasses import dataclass

import can

from yam_tools.can_bus import Adapter, list_adapters, open_bus

ALL_DEVICES = 0xFF
ENC_REQ = 0x50E
ENC_REPORT = 0x50F
ENC_EVENT = 0x510
ENC_JOYSTICK = 0x511
REQ_REPORT = 0x02
REQ_VERSION = 0x03
REPLY_FLAG = 1 << 7

COUNTS_PER_REV = 4096

ARB_ID_NAMES = {
    ENC_REQ: "req/reply",
    ENC_REPORT: "report",
    ENC_EVENT: "event",
    ENC_JOYSTICK: "joystick",
}


@dataclass
class EncoderReading:
    device: int
    position: int  # raw counts, int16
    velocity: int  # counts/s, int16
    inputs: int  # digital inputs bitmask

    @property
    def position_rad(self) -> float:
        return self.position * 2 * math.pi / COUNTS_PER_REV

    @property
    def position_deg(self) -> float:
        return self.position * 360 / COUNTS_PER_REV


def parse_report(data: bytes) -> EncoderReading | None:
    if len(data) != 6:
        return None
    device, position, velocity, inputs = struct.unpack(">BhhB", bytes(data))
    return EncoderReading(device=device, position=position, velocity=velocity, inputs=inputs)


def _drain(bus: can.BusABC) -> None:
    while bus.recv(timeout=0.001) is not None:
        pass


def broadcast(
    bus: can.BusABC, request: list[int], window: float = 0.5
) -> tuple[bool, list[can.Message]]:
    """Send one broadcast request to 0x50E and collect every reply in `window`.

    Returns (echoed, frames). NOTE: on this CANable 2 firmware a TX echo means
    the frame was accepted into one of the 3 hardware TX mailboxes, NOT that it
    was ACKed on the wire — use bus_alive() to judge bus health, never a single
    echo.
    """
    _drain(bus)
    bus.send(can.Message(arbitration_id=ENC_REQ, data=request, is_extended_id=False))
    echoed = False
    frames: list[can.Message] = []
    deadline = time.monotonic() + window
    while time.monotonic() < deadline:
        msg = bus.recv(timeout=0.02)
        if msg is None or msg.is_error_frame:
            continue
        if not msg.is_rx:
            echoed = echoed or msg.arbitration_id == ENC_REQ
        else:
            frames.append(msg)
    return echoed, frames


def bus_alive(bus: can.BusABC, probes: int = 6) -> bool:
    """True if some node is ACKing frames on the wire.

    On a dead bus the firmware still echoes the first ~3 sends (frames parked
    in the 3 hardware TX mailboxes, never transmitted), then goes quiet. Only
    sustained echoes across more sends than mailboxes prove a live bus.
    """
    _drain(bus)
    echoes = 0
    for _ in range(probes):
        try:
            bus.send(can.Message(arbitration_id=ENC_REQ, data=[ALL_DEVICES, REQ_VERSION], is_extended_id=False))
        except can.CanError:
            break
        deadline = time.monotonic() + 0.05
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.01)
            if msg and not msg.is_rx and msg.arbitration_id == ENC_REQ:
                echoes += 1
                break
        time.sleep(0.02)
    return echoes >= probes - 1


def discover_devices(bus: can.BusABC) -> tuple[bool, dict[int, str]]:
    """Broadcast a version request; every powered encoder answers with its firmware."""
    acked, frames = broadcast(bus, [ALL_DEVICES, REQ_VERSION])
    versions: dict[int, str] = {}
    for msg in frames:
        if msg.arbitration_id == ENC_REQ and len(msg.data) == 5 and msg.data[1] == (REQ_VERSION | REPLY_FLAG):
            versions[msg.data[0]] = f"{msg.data[2]}.{msg.data[3]}.{msg.data[4]}"
    return acked, versions


def read_positions(bus: can.BusABC) -> dict[int, EncoderReading]:
    """Broadcast a report request; collect one reading per device from 0x50F."""
    _, frames = broadcast(bus, [ALL_DEVICES, REQ_REPORT])
    readings: dict[int, EncoderReading] = {}
    for msg in frames:
        if msg.arbitration_id == ENC_REPORT:
            reading = parse_report(msg.data)
            if reading is not None:
                readings[reading.device] = reading
    return readings


def passive_listen(bus: can.BusABC, seconds: float) -> tuple[dict[int, int], dict[int, EncoderReading]]:
    """Count RX frames per arbitration id; decode streamed reports if any."""
    counts: dict[int, int] = {}
    streamed: dict[int, EncoderReading] = {}
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        msg = bus.recv(timeout=0.05)
        if msg is None or not msg.is_rx or msg.is_error_frame:
            continue
        counts[msg.arbitration_id] = counts.get(msg.arbitration_id, 0) + 1
        if msg.arbitration_id == ENC_REPORT:
            reading = parse_report(msg.data)
            if reading is not None:
                streamed[reading.device] = reading
    return counts, streamed


def print_readings(readings: dict[int, EncoderReading]) -> None:
    print("    dev  counts     rad      deg    vel c/s  inputs")
    for device in sorted(readings):
        r = readings[device]
        print(
            f"    {device:>3}  {r.position:>6}  {r.position_rad:+7.3f}  {r.position_deg:+7.1f}"
            f"  {r.velocity:>7}  0b{r.inputs:08b}"
        )


def probe_adapter(adapter: Adapter, listen_seconds: float, ping: bool, motors: bool) -> None:
    print(f"\n=== {adapter} ===")
    bus = open_bus(adapter)
    try:
        counts, streamed = passive_listen(bus, listen_seconds)
        if counts:
            ids = ", ".join(
                f"0x{i:03X}({ARB_ID_NAMES.get(i, '?')})×{n}" for i, n in sorted(counts.items())
            )
            print(f"  passive traffic ({listen_seconds:.1f}s): {ids}")
        else:
            print(f"  passive traffic ({listen_seconds:.1f}s): none")
        if streamed:
            print(f"  encoders streaming on 0x50F ({len(streamed)} device(s)):")
            print_readings(streamed)
        if not ping:
            return

        alive = bus_alive(bus)
        _, versions = discover_devices(bus)
        if not versions and not alive:
            print("  bus is dead: no node is ACKing frames — the encoder chain has no power,")
            print("  or CANH/CANL/GND aren't connected to this adapter")
            return
        if not versions:
            print("  bus is alive (sustained ACKs) but no encoder answered the version request")
            return

        summary = ", ".join(f"dev{d}: v{v}" for d, v in sorted(versions.items()))
        print(f"  encoders found: {len(versions)} [{summary}]")
        readings = read_positions(bus)
        if readings:
            print_readings(readings)
        else:
            print("  (no position reports returned)")

        if motors:
            _sweep_motors(bus)
    finally:
        bus.shutdown()


# --- optional DM motor sweep (follower-style arms; not used on encoder-only leaders) ---

MOTOR_IDS = list(range(1, 8))
MOTOR_RESPONSE_OFFSET = 16  # ReceiveMode.p16
FRAME_ENABLE = [0xFF] * 7 + [0xFC]
FRAME_DISABLE = [0xFF] * 7 + [0xFD]


def _sweep_motors(bus: can.BusABC) -> None:
    found = []
    for motor_id in MOTOR_IDS:
        _drain(bus)
        bus.send(can.Message(arbitration_id=motor_id, data=FRAME_ENABLE, is_extended_id=False))
        deadline = time.monotonic() + 0.1
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.01)
            if msg and msg.is_rx and msg.arbitration_id == motor_id + MOTOR_RESPONSE_OFFSET:
                found.append((motor_id, bytes(msg.data).hex(" ")))
                break
        bus.send(can.Message(arbitration_id=motor_id, data=FRAME_DISABLE, is_extended_id=False))
        time.sleep(0.01)
    if found:
        print(f"  DM motors responding: {found}")
    else:
        print("  DM motor sweep: none responded (expected on encoder-only leader arms)")


def main() -> None:
    parser = argparse.ArgumentParser(description="Probe YAM leader arms on gs_usb CAN adapters")
    parser.add_argument("--adapter", help="only probe the adapter with this USB serial")
    parser.add_argument("--listen", type=float, default=1.0, metavar="SECONDS", help="passive listen duration")
    parser.add_argument("--no-ping", action="store_true", help="passive sniff only, send nothing on the bus")
    parser.add_argument("--motors", action="store_true", help="also sweep DM motor ids 1-7 (follower arms)")
    args = parser.parse_args()

    adapters = list_adapters()
    if args.adapter:
        adapters = [a for a in adapters if a.serial == args.adapter]
    if not adapters:
        raise SystemExit("no gs_usb adapters found (VID 0x1D50 / PID 0x606F)")

    print(f"found {len(adapters)} gs_usb adapter(s)")
    for adapter in adapters:
        probe_adapter(adapter, listen_seconds=args.listen, ping=not args.no_ping, motors=args.motors)


if __name__ == "__main__":
    main()
