"""Live TUI for the bimanual teleop stream: right arm on top, left below,
stream/event log at the right.

The gauges ALWAYS show the live measured arm (computed locally from the raw
encoder telemetry in each sample, which stays live even while holding) — so
you see every movement without transmitting. Green = that arm is LIVE
(push-to-talk held, values going to the follower); blue/yellow = holding.
Each arm also gets an ASCII pose view: top-down (x,y) and side (x,z) plots of
the grasp point plus roll/pitch/yaw bars from the effective wxyz quaternion.

Live values need calibration.json and the FK model (vendor checkout) on this
machine; without them the TUI falls back to showing the wire's (latched)
command values.

Usage:
    uv run python -m yam_tools.tui                  # local publisher
    uv run python -m yam_tools.tui akatosh          # from another tailnet box
"""

from __future__ import annotations

import argparse
import collections
import math
import socket
import time

from rich.console import Group
from rich.layout import Layout
from rich.live import Live
from rich.panel import Panel
from rich.text import Text

from yam_tools.stream import (
    ARM_SIDES,
    COUNTS_TO_RAD,
    KEEPALIVE_S,
    MAGIC_BYE,
    MAGIC_SUB,
    NUM_DEVICES,
    NUM_JOINTS,
    UDP_PORT,
    teleop,
)

GAUGE_RANGE_DEG = 180.0
LOG_LINES = 200
SAMPLE_LOG_EVERY_S = 0.5
FPS = 20

# Workspace box for the position plots (arm base frame, metres).
X_LIM = (-0.1, 0.7)
Y_LIM = (-0.45, 0.45)
Z_LIM = (-0.05, 0.75)
PLOT_W = 25
PLOT_H = 7


def _load_local_model():
    """calibration + FK for live display; None if unavailable (remote TUI)."""
    try:
        from yam_tools.calibrate import load_calibration
        from yam_tools.fk import GraspSiteFK

        return load_calibration(), GraspSiteFK()
    except Exception:
        return None, None


CALIBRATION, FK = _load_local_model()
EE_HOME = FK.grasp_pose([0.0] * NUM_JOINTS) if FK else None  # (pos, quat) at the zero pose
_CAL_MTIME = 0.0


def refresh_calibration() -> bool:
    """Re-read calibration.json when the publisher rewrites it (zero button /
    PTT engage), so the live display re-zeros instantly. Returns True on reload."""
    global CALIBRATION, _CAL_MTIME
    if CALIBRATION is None:
        return False
    try:
        from yam_tools.calibrate import CALIBRATION_PATH, load_calibration

        mtime = CALIBRATION_PATH.stat().st_mtime
        if mtime != _CAL_MTIME:
            _CAL_MTIME = mtime
            CALIBRATION = load_calibration()
            return True
    except OSError:
        pass
    return False


def quat_conj_mul(q: list[float], ref: list[float]) -> list[float]:
    """q * conj(ref): rotation of q relative to ref (identity when q == ref)."""
    w1, x1, y1, z1 = q
    w2, x2, y2, z2 = ref[0], -ref[1], -ref[2], -ref[3]
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


class StreamStats:
    def __init__(self) -> None:
        self.last_seq: int | None = None
        self.last_arrival: float | None = None
        self.mean_gap: float | None = None
        self.jitter_ms = 0.0
        self.gaps = 0
        self.received = 0
        self.rate = 0.0
        self._window_start = time.monotonic()
        self._window_count = 0
        self.latency_ms = 0.0

    def on_sample(self, seq: int, t_wall: float) -> bool:
        arrival = time.monotonic()
        self.received += 1
        self._window_count += 1
        if arrival - self._window_start >= 1.0:
            self.rate = self._window_count / (arrival - self._window_start)
            self._window_start, self._window_count = arrival, 0
        if self.last_arrival is not None:
            gap = arrival - self.last_arrival
            self.mean_gap = gap if self.mean_gap is None else 0.98 * self.mean_gap + 0.02 * gap
            self.jitter_ms = 0.9 * self.jitter_ms + 0.1 * abs(gap - self.mean_gap) * 1000
        self.last_arrival = arrival
        self.latency_ms = (time.time() - t_wall) * 1000
        gapped = self.last_seq is not None and 1 < (seq - self.last_seq) % (1 << 32) < (1 << 31)
        if gapped:
            self.gaps += 1
        self.last_seq = seq
        return gapped


def quat_to_rpy(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def parse_arm(st, side: str) -> dict:
    arm = {
        "present": bool(st.present),
        "paused": bool(st.paused),
        "wire_deg": [math.degrees(st.jointPositions[i]) for i in range(NUM_JOINTS)],
        "stale": [bool(s) for s in st.jointStale],
        "gripper": float(st.gripper),
        "gripper_stale": bool(st.gripperStale),
        "buttons": int(st.buttons),
        "raw": [int(v) for v in st.rawCounts] if len(st.rawCounts) == NUM_DEVICES else None,
        "ee": [float(v) for v in st.eePos] if st.eeValid and len(st.eePos) == 3 else None,
        "quat": [float(v) for v in st.eeQuat] if st.eeValid and len(st.eeQuat) == 4 else None,
        "pinned": bool(st.eeOrientationPinned),
        "live_view": False,
    }
    # Live view: recompute joint angles/grip from the raw (never-latched)
    # counts so the gauges track the physical arm even while holding. The
    # pose block instead shows the wire's task-space TARGET (the command).
    if CALIBRATION is not None and arm["raw"] is not None and arm["present"]:
        cal = CALIBRATION["arms"][side]
        locked = set(cal["locked_joints"])
        angles = []
        for i in range(NUM_JOINTS):
            d = cal["joint_devices"][i]
            if (i + 1) in locked:
                angles.append(0.0)
            else:
                angles.append((arm["raw"][d] - cal["offsets_counts"][d]) * cal["directions"][d] * COUNTS_TO_RAD)
        g = cal["gripper_device"]
        span = cal["gripper_span_counts"] or 1
        arm.update(
            live_view=True,
            live_deg=[math.degrees(a) for a in angles],
            live_grip=min(1.0, max(0.0, (arm["raw"][g] - cal["offsets_counts"][g]) / span)),
        )
    return arm


def gauge(value_deg: float, stale: bool, width: int, hot: bool) -> Text:
    track = width - 2
    frac = max(-1.0, min(1.0, value_deg / GAUGE_RANGE_DEG))
    marker = round((frac + 1) / 2 * (track - 1))
    center = (track - 1) // 2
    chars = ["●" if i == marker else ("┼" if i == center else "─") for i in range(track)]
    style = "red" if stale else ("green" if hot else "cyan")
    text = Text("[", style="dim")
    text.append("".join(chars), style=style)
    text.append("]", style="dim")
    return text


def bar(fraction: float, stale: bool, width: int, hot: bool) -> Text:
    track = width - 2
    filled = round(max(0.0, min(1.0, fraction)) * track)
    text = Text("[", style="dim")
    text.append("█" * filled + "░" * (track - filled), style="red" if stale else ("green" if hot else "cyan"))
    text.append("]", style="dim")
    return text


def small_bar(value_deg: float, width: int, hot: bool) -> Text:
    track = width
    frac = max(-1.0, min(1.0, value_deg / 180.0))
    marker = round((frac + 1) / 2 * (track - 1))
    chars = ["●" if i == marker else ("|" if i == (track - 1) // 2 else "·") for i in range(track)]
    return Text("".join(chars), style="green" if hot else "cyan")


def mini_plot(title: str, ax: float, ay: float, xlim, ylim, hot: bool) -> list[str]:
    """ASCII scatter: one dot in a boxed grid; returns list of plain lines."""
    w, h = PLOT_W, PLOT_H
    fx = (ax - xlim[0]) / (xlim[1] - xlim[0])
    fy = (ay - ylim[0]) / (ylim[1] - ylim[0])
    inside = 0.0 <= fx <= 1.0 and 0.0 <= fy <= 1.0
    cx = min(w - 1, max(0, round(fx * (w - 1))))
    cy = min(h - 1, max(0, round((1.0 - fy) * (h - 1))))  # top row = max
    lines = [f"┌{title.center(w, '─')}┐"]
    for r in range(h):
        row = "".join("●" if (r == cy and c == cx and inside) else " " for c in range(w))
        lines.append(f"│{row}│")
    lines.append("└" + "─" * w + "┘")
    return lines


def pose_block(arm: dict, hot: bool) -> list[Text]:
    # The wire's eePos/eeQuat: the task-space TARGET the follower chases.
    ee = arm["ee"]
    quat = arm["quat"]
    if ee is None:
        return []
    x, y, z = ee
    top = mini_plot(f" top x/y ", y, x, Y_LIM, X_LIM, hot)  # horizontal=y, vertical=x (forward up)
    side = mini_plot(f" side x/z ", x, z, X_LIM, Z_LIM, hot)  # horizontal=x, vertical=z
    style = "green" if hot else "cyan"
    lines = [Text(" " + a + "  " + b, style=style) for a, b in zip(top, side)]

    # Δ from the zero pose: reads 0.000 / identity right after zeroing.
    if EE_HOME is not None:
        dx, dy, dz = (v - h for v, h in zip(ee, EE_HOME[0]))
        dquat = quat_conj_mul(quat, EE_HOME[1]) if quat is not None else None
    else:
        dx, dy, dz = x, y, z
        dquat = quat
    header = Text(" Δtgt ", style="bold")
    header.append("(tracking) " if hot else "(latched)  ", style="bold green" if hot else "dim")
    header.append(f"xyz {dx:+.3f} {dy:+.3f} {dz:+.3f} m", style=style)
    if dquat is not None:
        w, qx, qy, qz = dquat
        header.append(f"   wxyz {w:+.3f} {qx:+.3f} {qy:+.3f} {qz:+.3f}", style=style)
        header.append("  PINNED" if arm["pinned"] else "", style="bold cyan")
    lines.insert(0, header)
    if dquat is not None:
        roll, pitch, yaw = (math.degrees(v) for v in quat_to_rpy(*dquat))
        rpy = Text(" Δrpy ", style="bold")
        for name, v in (("r", roll), ("p", pitch), ("y", yaw)):
            rpy.append(f"{name}{v:+7.1f}° ", style=style)
            rpy.append_text(small_bar(v, 11, hot))
            rpy.append("  ")
        lines.append(rpy)
    return lines


def arm_panel(side: str, arm: dict | None, width: int, tall: bool) -> Panel:
    if arm is None:
        return Panel(Text("\n waiting for data...", style="dim"), title=f"{side} arm", border_style="blue")
    if not arm["present"]:
        return Panel(Text("\n not connected (adapter absent) ", style="dim"), title=f"{side} arm", border_style="red")

    hot = not arm["paused"]  # transmitting
    gauge_w = max(20, width - 30)
    view_deg = arm["live_deg"] if arm["live_view"] else arm["wire_deg"]
    view_grip = arm["live_grip"] if arm["live_view"] else arm["gripper"]

    lines: list[Text] = []
    if hot:
        lines.append(Text(" ● LIVE — transmitting to follower ", style="bold white on green"))
    else:
        lines.append(Text(" ⏸ HOLDING — moves shown here are NOT transmitted (hold PTT) ", style="bold black on yellow"))
    for i in range(NUM_JOINTS):
        deg = view_deg[i]
        stale = arm["stale"][i] if hot else False
        row = Text(f" m{i + 1} ", style="bold")
        row.append_text(gauge(deg, stale, gauge_w, hot))
        row.append(f" {deg:+8.2f}°", style="red" if stale else ("green" if hot else "white"))
        if stale:
            row.append(" STALE", style="bold red")
        lines.append(row)
    grip_row = Text(" grip ", style="bold")
    grip_row.append_text(bar(view_grip, arm["gripper_stale"] and hot, gauge_w, hot))
    grip_row.append(f" {view_grip:5.2f}", style="green" if hot else "white")
    lines.append(grip_row)
    btn_row = Text(" btns ", style="bold")
    for b, label in ((0, "zero"), (1, "ptt")):
        pressed = bool(arm["buttons"] & (1 << b))
        btn_row.append(f" [{'●' if pressed else ' '}] {label} ", style="bold green" if pressed else "dim")
    if not arm["live_view"]:
        btn_row.append("   (wire values — no local calibration/FK)", style="dim")
    lines.append(btn_row)
    if tall:
        lines.extend(pose_block(arm, hot))
    else:
        block = pose_block(arm, hot)
        lines.extend(block[:1] + block[-1:])  # numbers + rpy only, skip plots

    return Panel(Group(*lines), title=f"{side} arm  (±{GAUGE_RANGE_DEG:.0f}°)", border_style="green" if hot else "blue")


def main() -> None:
    parser = argparse.ArgumentParser(description="TUI for the bimanual leader stream")
    parser.add_argument("host", nargs="?", default="127.0.0.1", help="publisher hostname or IP")
    parser.add_argument("--port", type=int, default=UDP_PORT)
    args = parser.parse_args()

    server = (args.host, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    sock.sendto(MAGIC_SUB, server)

    stats = StreamStats()
    log: collections.deque[Text] = collections.deque(maxlen=LOG_LINES)
    log.append(Text(f"subscribed to {args.host}:{args.port}", style="bold"))
    log.append(Text("live view: local calibration+FK " + ("loaded" if FK else "UNAVAILABLE (showing wire values)"),
                    style="bold" if FK else "bold red"))
    last_keepalive = time.monotonic()
    last_sample_log = 0.0
    last_silent_log = 0.0
    prev: dict[str, dict | None] = {side: None for side in ARM_SIDES}
    latest: dict | None = None

    def logline(message: str, style: str = "") -> None:
        stamp = time.strftime("%H:%M:%S")
        entry = Text(f"{stamp} ", style="dim")
        entry.append(message, style=style)
        log.append(entry)

    layout = Layout()
    layout.split_row(Layout(name="gauges", ratio=3), Layout(name="log", ratio=2))
    layout["gauges"].split_column(Layout(name="arm_right"), Layout(name="arm_left"))

    try:
        with Live(layout, refresh_per_second=FPS, screen=True) as live:
            last_cal_check = 0.0
            while True:
                now = time.monotonic()
                if now - last_keepalive >= KEEPALIVE_S:
                    sock.sendto(MAGIC_SUB, server)
                    last_keepalive = now
                if now - last_cal_check >= 0.5:
                    last_cal_check = now
                    if refresh_calibration():
                        logline("calibration reloaded (re-zeroed)", "bold green")

                while True:
                    try:
                        data, _ = sock.recvfrom(4096)
                    except BlockingIOError:
                        break
                    with teleop.LeaderState.from_bytes(data) as st:
                        sample = {
                            "seq": int(st.seq),
                            "t_wall": float(st.tWall),
                            "right": parse_arm(st.right, "right"),
                            "left": parse_arm(st.left, "left"),
                        }
                    if stats.on_sample(sample["seq"], sample["t_wall"]):
                        logline(f"seq gap (total {stats.gaps})", "yellow")
                    latest = sample

                if latest is not None:
                    for side in ARM_SIDES:
                        arm, old = latest[side], prev[side]
                        if old is not None and arm["present"]:
                            if arm["paused"] != old["paused"]:
                                logline(
                                    f"[{side[0].upper()}] " + ("HOLDING (pose latched)" if arm["paused"] else "LIVE (clutch engaged)"),
                                    "bold yellow" if arm["paused"] else "bold green",
                                )
                            if arm["buttons"] != old["buttons"]:
                                logline(f"[{side[0].upper()}] buttons 0b{old['buttons']:02b} -> 0b{arm['buttons']:02b}", "bold green")
                        prev[side] = arm
                    if now - last_sample_log >= SAMPLE_LOG_EVERY_S:
                        last_sample_log = now
                        for side in ARM_SIDES:
                            arm = latest[side]
                            if arm["present"]:
                                deg = arm["live_deg"] if arm["live_view"] else arm["wire_deg"]
                                grip = arm["live_grip"] if arm["live_view"] else arm["gripper"]
                                joints = " ".join(f"{d:+7.1f}" for d in deg)
                                logline(f"[{side[0].upper()}] {joints}  g {grip:4.2f}")

                    width = max(40, live.console.width * 3 // 5)
                    tall = live.console.height >= 46
                    layout["arm_right"].update(arm_panel("right", latest["right"], width, tall))
                    layout["arm_left"].update(arm_panel("left", latest["left"], width, tall))
                else:
                    layout["arm_right"].update(arm_panel("right", None, 60, False))
                    layout["arm_left"].update(arm_panel("left", None, 60, False))

                if stats.last_arrival and now - stats.last_arrival > 0.5:
                    if now - last_silent_log > 5.0:
                        last_silent_log = now
                        logline("stream silent >0.5s (publisher down?)", "bold red")
                    layout["arm_right"].update(
                        Panel(Text("\n STREAM SILENT — publisher down?", style="bold red"), border_style="red")
                    )

                title = (
                    f"stream log — {stats.rate:5.1f}/s  jit {stats.jitter_ms:4.1f}ms"
                    f"  gaps {stats.gaps}  lat~{stats.latency_ms:5.1f}ms"
                )
                layout["log"].update(Panel(Group(*log), title=title, border_style="blue"))
                time.sleep(1.0 / FPS)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            sock.sendto(MAGIC_BYE, server)
        except OSError:
            pass
        sock.close()
        print(f"unsubscribed: {stats.received} samples, {stats.gaps} gaps")


if __name__ == "__main__":
    main()
