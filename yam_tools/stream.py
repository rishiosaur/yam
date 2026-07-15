"""Shared wire-protocol pieces for the teleop stream.

Transport: UDP, latest-wins. The publisher binds UDP_PORT; a receiver
"connects" by sending MAGIC_SUB to it (and re-sends it at least once per
second as a keepalive). The publisher streams one capnp LeaderState per
datagram to every address whose keepalive is younger than SUB_TIMEOUT_S.
MAGIC_BYE unsubscribes immediately. There is no TCP anywhere in the hot path.
"""

from __future__ import annotations

import math
from pathlib import Path

import capnp

capnp.remove_import_hook()

SCHEMA_PATH = Path(__file__).resolve().parent.parent / "proto" / "teleop.capnp"
teleop = capnp.load(str(SCHEMA_PATH))

UDP_PORT = 41999
MAGIC_SUB = b"YAMTELEOP1 SUB"
MAGIC_BYE = b"YAMTELEOP1 BYE"
KEEPALIVE_S = 1.0  # receivers should re-send MAGIC_SUB at least this often
SUB_TIMEOUT_S = 5.0  # publisher drops a subscriber this long after its last SUB

NUM_DEVICES = 7
NUM_JOINTS = 6
GRIPPER_DEVICE = 6  # trigger encoder on the teaching handle
COUNTS_TO_RAD = 2 * math.pi / 4096
STALE_AFTER_S = 0.1  # device marked stale if silent this long

ARM_SIDES = ("right", "left")  # wire order; TUI shows right on top
