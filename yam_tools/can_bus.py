"""Discovery and opening of gs_usb (CANable/candleLight) CAN adapters.

macOS has no SocketCAN, so these adapters are driven as raw USB devices via
pyusb/libusb through python-can's ``gs_usb`` backend. Two macOS quirks shape
this module:

- With more than one adapter plugged in, selection must be deterministic, so
  adapters are keyed by USB serial number.
- Opening a bus resets the device, which makes macOS re-enumerate it at a NEW
  USB address (and can transiently report a kernel driver on its interface).
  So (bus, address) is resolved freshly from the serial on every open attempt,
  with retries.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import can
import usb.core
from can.interfaces import gs_usb as _can_gs_usb_mod
from gs_usb import gs_usb as _gs_usb_mod
from gs_usb.constants import (
    GS_CAN_MODE_HW_TIMESTAMP,
    GS_CAN_MODE_LISTEN_ONLY,
    GS_CAN_MODE_LOOP_BACK,
    GS_CAN_MODE_NORMAL,
    GS_CAN_MODE_ONE_SHOT,
)
from gs_usb.gs_usb_structures import DeviceMode

GS_USB_VID = 0x1D50
GS_USB_PID = 0x606F

_BREQ_MODE = 2
_MODE_RESET = 0
_MODE_START = 1


def _start_without_usb_reset(self, flags=(GS_CAN_MODE_NORMAL | GS_CAN_MODE_HW_TIMESTAMP)):
    """Replacement for GsUsb.start() that never issues a USB device reset.

    The stock start() calls usb reset, which makes macOS re-enumerate the
    device at a new address mid-open — the handle it keeps using goes stale
    and open fails with Access denied / Entity not found, flakily. A CAN-mode
    RESET control transfer clears any previous session just as well.
    """
    try:
        self.gs_usb.ctrl_transfer(0x41, _BREQ_MODE, 0, 0, DeviceMode(_MODE_RESET, 0).pack())
    except usb.core.USBError:
        pass
    flags &= self.device_capability.feature
    flags &= GS_CAN_MODE_LISTEN_ONLY | GS_CAN_MODE_LOOP_BACK | GS_CAN_MODE_ONE_SHOT | GS_CAN_MODE_HW_TIMESTAMP
    self.device_flags = flags
    self.gs_usb.ctrl_transfer(0x41, _BREQ_MODE, 0, 0, DeviceMode(_MODE_START, flags).pack())


_gs_usb_mod.GsUsb.start = _start_without_usb_reset


_orig_recv_internal = _can_gs_usb_mod.GsUsbBus._recv_internal


def _recv_internal_min_1ms(self, timeout):
    """Clamp receive timeouts to >=1 ms before they reach the gs_usb backend.

    python-can's recv() retry loop hands its leftover time budget to
    _recv_internal, which converts it with round(timeout * 1000): anything
    under 0.5 ms becomes 0, and libusb treats 0 as WAIT FOREVER. On a silent
    bus that turns a sub-millisecond poll into a permanent hang.
    """
    if timeout is not None and 0 < timeout < 0.001:
        timeout = 0.001
    return _orig_recv_internal(self, timeout)


_can_gs_usb_mod.GsUsbBus._recv_internal = _recv_internal_min_1ms


@dataclass(frozen=True)
class Adapter:
    serial: str
    product: str

    def __str__(self) -> str:
        return f"{self.product} serial={self.serial}"


def list_adapters() -> list[Adapter]:
    """Return connected gs_usb adapters, sorted by serial for stable ordering."""
    devices = usb.core.find(find_all=True, idVendor=GS_USB_VID, idProduct=GS_USB_PID)
    adapters = [Adapter(serial=dev.serial_number, product=dev.product) for dev in devices]
    return sorted(adapters, key=lambda a: a.serial)


def open_bus(adapter: Adapter, bitrate: int = 1_000_000, attempts: int = 4) -> can.BusABC:
    """Open a python-can bus on one specific adapter (YAM buses run at 1 Mbps)."""
    last_error: Exception | None = None
    for attempt in range(attempts):
        if attempt:
            time.sleep(0.5)
        dev = usb.core.find(
            idVendor=GS_USB_VID,
            idProduct=GS_USB_PID,
            custom_match=lambda d: d.serial_number == adapter.serial,
        )
        if dev is None:
            last_error = RuntimeError(f"adapter {adapter.serial} not currently enumerated")
            continue
        try:
            return can.Bus(
                interface="gs_usb",
                channel=adapter.serial,
                bus=dev.bus,
                address=dev.address,
                bitrate=bitrate,
            )
        except (usb.core.USBError, can.CanInitializationError) as exc:
            last_error = exc
    raise RuntimeError(f"could not open {adapter} after {attempts} attempts: {last_error}")
