"""Reference teleop receiver: subscribes to a publisher and prints live joint
state plus stream-health stats. Use it to verify connectivity and measure
rate/jitter before pointing a real controller at the stream.

Usage:
    uv run python -m yam_tools.receiver 100.90.200.28
    uv run python -m yam_tools.receiver akatosh --port 41999
"""

from __future__ import annotations

import argparse
import math
import socket
import sys
import time

from yam_tools.stream import KEEPALIVE_S, MAGIC_BYE, MAGIC_SUB, NUM_JOINTS, UDP_PORT, teleop


def main() -> None:
    parser = argparse.ArgumentParser(description="Subscribe to a leader-arm stream")
    parser.add_argument("host", help="publisher hostname or IP (tailnet name works)")
    parser.add_argument("--port", type=int, default=UDP_PORT)
    args = parser.parse_args()

    server = (args.host, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.25)
    sock.sendto(MAGIC_SUB, server)
    print(f"subscribed to {args.host}:{args.port} — waiting for data (Ctrl-C to stop)")

    last_keepalive = time.monotonic()
    last_render = 0.0
    last_seq: int | None = None
    last_arrival: float | None = None
    mean_gap: float | None = None
    gaps = 0
    received = 0
    jitter_ms = 0.0
    window_start = time.monotonic()
    window_count = 0
    rate = 0.0

    try:
        while True:
            now = time.monotonic()
            if now - last_keepalive >= KEEPALIVE_S:
                sock.sendto(MAGIC_SUB, server)
                last_keepalive = now
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                sys.stdout.write("\r  no data (publisher down? not subscribed?)          ")
                sys.stdout.flush()
                continue

            arrival = time.monotonic()
            received += 1
            window_count += 1
            if arrival - window_start >= 1.0:
                rate = window_count / (arrival - window_start)
                window_start, window_count = arrival, 0
            if last_arrival is not None:
                gap = arrival - last_arrival
                mean_gap = gap if mean_gap is None else 0.98 * mean_gap + 0.02 * gap
                jitter_ms = 0.9 * jitter_ms + 0.1 * abs(gap - mean_gap) * 1000
            last_arrival = arrival

            with teleop.LeaderState.from_bytes(data) as st:
                if last_seq is not None and (st.seq - last_seq) % (1 << 32) > 1:
                    gaps += 1
                last_seq = st.seq
                approx_latency_ms = (time.time() - st.tWall) * 1000

                if arrival - last_render < 0.1:
                    continue
                last_render = arrival
                parts = []
                for side, arm in (("R", st.right), ("L", st.left)):
                    if not arm.present:
                        parts.append(f"{side}:absent")
                        continue
                    mode = "hold" if arm.paused else "LIVE"
                    joints = " ".join(
                        f"{math.degrees(arm.jointPositions[i]):+6.1f}{'!' if arm.jointStale[i] else ''}"
                        for i in range(NUM_JOINTS)
                    )
                    parts.append(f"{side}[{mode}] {joints} g:{arm.gripper:4.2f}{'!' if arm.gripperStale else ''}")
                sys.stdout.write(
                    f"\r{'  |  '.join(parts)} | {rate:5.1f}/s jit {jitter_ms:4.1f}ms gaps {gaps}"
                    f" lat~{approx_latency_ms:5.1f}ms  "
                )
                sys.stdout.flush()
    except KeyboardInterrupt:
        sock.sendto(MAGIC_BYE, server)
        print(f"\nunsubscribed: {received} samples, {gaps} gaps")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
