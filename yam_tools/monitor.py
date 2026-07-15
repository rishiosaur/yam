"""Live bus-health monitor: continuously sends encoder report requests and
prints a rolling ACK rate plus any frame received. Run it while reseating
connectors, changing USB ports, or flipping termination switches — the ACK
rate reacts immediately, so you can localize a marginal connection by touch.

Usage:
    uv run python -m yam_tools.monitor 005C          # adapter serial prefix
    uv run python -m yam_tools.monitor 005C --hz 10
"""

from __future__ import annotations

import argparse
import sys
import time

import can

from yam_tools.can_bus import list_adapters, open_bus

ENC_REQ = 0x50E
REQ_REPORT = 0x02
ALL_DEVICES = 0xFF
WINDOW = 50  # rolling window size (frames)


def main() -> None:
    parser = argparse.ArgumentParser(description="Live CAN bus health monitor")
    parser.add_argument("serial", help="adapter USB serial (prefix ok)")
    parser.add_argument("--hz", type=float, default=5.0, help="probe frequency")
    args = parser.parse_args()

    matches = [a for a in list_adapters() if a.serial.startswith(args.serial)]
    if len(matches) != 1:
        raise SystemExit(f"need exactly one adapter matching {args.serial!r}, found {len(matches)}")
    adapter = matches[0]
    print(f"monitoring {adapter} — Ctrl-C to stop")
    print("sending encoder report requests; watch ACK% while you wiggle/reseat things")
    print("note: the first ~3 frames always 'ACK' (TX mailboxes) — ignore the initial spike;")
    print("      a live bus holds near 100%, a dead one decays to 0\n")

    bus = open_bus(adapter)
    outcomes: list[bool] = []
    sent = 0
    rx_seen = 0
    try:
        period = 1.0 / args.hz
        while True:
            t0 = time.monotonic()
            try:
                bus.send(can.Message(arbitration_id=ENC_REQ, data=[ALL_DEVICES, REQ_REPORT], is_extended_id=False))
            except can.CanError:
                outcomes.append(False)
            else:
                acked = False
                while time.monotonic() - t0 < period:
                    m = bus.recv(timeout=0.01)
                    if m is None:
                        continue
                    if not m.is_rx and m.arbitration_id == ENC_REQ:
                        acked = True
                    elif m.is_rx and not m.is_error_frame:
                        rx_seen += 1
                        print(f"\n  RX id=0x{m.arbitration_id:03X} dlc={m.dlc} data={bytes(m.data).hex(' ')}")
                outcomes.append(acked)
            sent += 1
            outcomes = outcomes[-WINDOW:]
            pct = 100 * sum(outcomes) / len(outcomes)
            bar = "#" * int(pct / 5)
            sys.stdout.write(f"\r  ACK {pct:5.1f}% [{bar:<20}] sent={sent} rx={rx_seen}   ")
            sys.stdout.flush()
    except KeyboardInterrupt:
        print(f"\nstopped: {sent} sent, rolling ACK {100 * sum(outcomes) / max(1, len(outcomes)):.1f}%, {rx_seen} RX frames")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
