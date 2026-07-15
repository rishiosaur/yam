"""Adapter self-test: run each CANable in CAN loopback mode and verify a frame
makes the round trip. In loopback the CAN core ACKs its own frames, so this
passes with nothing connected — proving the adapter's USB + CAN TX/RX path
works and isolating any remaining fault to external wiring/power.

Usage:
    uv run python -m yam_tools.selftest
"""

from __future__ import annotations

import time

import usb.core
from gs_usb.constants import GS_CAN_MODE_LOOP_BACK
from gs_usb.gs_usb import GsUsb
from gs_usb.gs_usb_frame import GS_USB_NONE_ECHO_ID, GsUsbFrame

from yam_tools.can_bus import GS_USB_PID, GS_USB_VID, list_adapters

# 1 Mbps timing matching what python-can programs for the CANable 2's reported
# 170 MHz CAN clock: brp=10 -> 17 tq/bit, sample point 15/17 = 88.2%.
TIMING_1M_170MHZ = dict(prop_seg=1, phase_seg1=13, phase_seg2=2, sjw=2, brp=10)


def _find_gs_usb(serial: str, attempts: int = 4) -> GsUsb | None:
    """(Re)locate one adapter by serial; the USB address changes after resets."""
    for attempt in range(attempts):
        if attempt:
            time.sleep(0.5)
        dev = usb.core.find(
            idVendor=GS_USB_VID,
            idProduct=GS_USB_PID,
            custom_match=lambda d: d.serial_number == serial,
        )
        if dev is not None:
            return GsUsb(dev)
    return None


def selftest(serial: str) -> bool:
    dev = _find_gs_usb(serial)
    if dev is None:
        print(f"--- {serial}: not found on USB")
        return False

    feature = dev.device_capability.feature
    fclk = dev.device_capability.fclk_can
    supports_loopback = bool(feature & GS_CAN_MODE_LOOP_BACK)
    print(f"--- {serial}: fclk={fclk / 1e6:.0f} MHz, features=0x{feature:x}, loopback={'yes' if supports_loopback else 'NO'}")
    if not supports_loopback:
        print("    firmware does not support loopback; cannot self-test this way")
        return False

    dev.set_timing(**TIMING_1M_170MHZ)
    # start() resets the device; on macOS the old handle can go stale mid-call,
    # so retry via a fresh scan.
    for attempt in range(4):
        try:
            dev.start(GS_CAN_MODE_LOOP_BACK)
            break
        except usb.core.USBError as exc:
            print(f"    start attempt {attempt + 1} failed ({exc}); rescanning")
            time.sleep(0.5)
            dev = _find_gs_usb(serial)
            if dev is None:
                print("    adapter disappeared from USB")
                return False
            dev.set_timing(**TIMING_1M_170MHZ)
    else:
        return False

    try:
        dev.send(GsUsbFrame(can_id=0x123, data=[0xDE, 0xAD, 0xBE, 0xEF]))
        got = []
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            frame = GsUsbFrame()
            if not dev.read(frame=frame, timeout_ms=50):
                continue
            kind = "rx" if frame.echo_id == GS_USB_NONE_ECHO_ID else "echo"
            got.append(kind)
            print(f"    loopback {kind}: id=0x{frame.arbitration_id:03X} data={bytes(frame.data[:frame.can_dlc]).hex(' ')}")
            if "rx" in got and "echo" in got:
                break
        passed = bool(got)
        print(f"    RESULT: {'PASS' if passed else 'FAIL — frame never came back'}")
        return passed
    finally:
        dev.stop()


def main() -> None:
    adapters = list_adapters()
    if not adapters:
        raise SystemExit("no gs_usb adapters found")
    results = {a.serial: selftest(a.serial) for a in adapters}
    print()
    for serial, passed in results.items():
        print(f"{serial}: {'PASS' if passed else 'FAIL'}")


if __name__ == "__main__":
    main()
