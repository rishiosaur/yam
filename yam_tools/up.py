"""One command to bring up the whole leader side: starts the publisher in the
background (logging to publisher.log), waits until it's actually serving,
then runs the TUI in the foreground. Quitting the TUI (Ctrl-C or q) stops the
publisher too.

Usage:
    uv run python -m yam_tools.up
    uv run python -m yam_tools.up --adapter 004A --trigger-only
"""

from __future__ import annotations

import argparse
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

from yam_tools.stream import MAGIC_BYE, MAGIC_SUB, UDP_PORT

REPO_ROOT = Path(__file__).resolve().parent.parent
LOG_PATH = REPO_ROOT / "publisher.log"
STARTUP_TIMEOUT_S = 8.0


def wait_for_stream(port: int, publisher: subprocess.Popen) -> bool:
    """Subscribe locally and wait for the first datagram (or publisher death)."""
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.settimeout(0.3)
    server = ("127.0.0.1", port)
    deadline = time.monotonic() + STARTUP_TIMEOUT_S
    try:
        while time.monotonic() < deadline:
            if publisher.poll() is not None:
                return False
            try:
                probe.sendto(MAGIC_SUB, server)
                probe.recvfrom(2048)
                probe.sendto(MAGIC_BYE, server)
                return True
            except socket.timeout:
                continue
    finally:
        probe.close()
    return False


def main() -> None:
    parser = argparse.ArgumentParser(description="Start publisher + TUI together")
    parser.add_argument("--adapter", default="", help="adapter USB serial prefix")
    parser.add_argument("--port", type=int, default=UDP_PORT)
    parser.add_argument("--trigger-only", action="store_true", help="pass through to the publisher")
    args = parser.parse_args()

    # Fail fast if a publisher (ours or anyone's) already owns the port —
    # otherwise the startup probe below would happily detect THAT stream and
    # we'd babysit a dead child process.
    port_check = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        port_check.bind(("0.0.0.0", args.port))
    except OSError:
        raise SystemExit(
            f"udp/{args.port} is already in use — a publisher is probably running.\n"
            f"either just run the TUI against it (uv run python -m yam_tools.tui),\n"
            f"or stop it first: pkill -f yam_tools.publisher"
        )
    finally:
        port_check.close()

    pub_cmd = [sys.executable, "-m", "yam_tools.publisher", "--port", str(args.port)]
    if args.adapter:
        pub_cmd += ["--adapter", args.adapter]
    if args.trigger_only:
        pub_cmd += ["--trigger-only"]

    log = LOG_PATH.open("w")
    publisher = subprocess.Popen(
        pub_cmd,
        stdout=log,
        stderr=subprocess.STDOUT,
        env={**os.environ, "PYTHONUNBUFFERED": "1"},
        cwd=REPO_ROOT,
    )
    print(f"starting publisher (pid {publisher.pid}, log: {LOG_PATH})...", flush=True)

    if not wait_for_stream(args.port, publisher):
        publisher.terminate()
        publisher.wait(timeout=3)
        log.close()
        print("\npublisher failed to start — log tail:", flush=True)
        print("".join(LOG_PATH.read_text().splitlines(keepends=True)[-8:]), flush=True)
        print("hints: port busy -> pkill -f yam_tools.publisher ; adapter busy -> stop other CAN tools", flush=True)
        raise SystemExit(1)

    print("publisher is streaming; launching TUI (Ctrl-C to stop both)", flush=True)
    try:
        subprocess.run([sys.executable, "-m", "yam_tools.tui", "127.0.0.1", "--port", str(args.port)], cwd=REPO_ROOT)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.terminate()
        try:
            publisher.wait(timeout=3)
        except subprocess.TimeoutExpired:
            publisher.kill()
        log.close()
        print(f"publisher stopped (full log: {LOG_PATH})", flush=True)


if __name__ == "__main__":
    main()
