"""Forward kinematics of the follower's grasp point from leader joint angles.

Loads the vendor MuJoCo model (YAM arm + linear_4310 gripper, from the
vendor/i2rt checkout) and evaluates where `grasp_site` sits in the ARM BASE
frame for a given 6-joint vector. The publisher streams this as the Cartesian
target (`eePos`) so a receiver in IK mode needs no joint mapping at all.

FK only — IK lives on the receiver. mj_kinematics costs microseconds, fine at
2 arms x 200 Hz.
"""

from __future__ import annotations

import sys
from pathlib import Path

VENDOR_PATH = Path(__file__).resolve().parent.parent / "vendor" / "i2rt"

GRASP_SITE = "grasp_site"


def quat_mul(a: list[float], b: list[float]) -> list[float]:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


def quat_conj(q: list[float]) -> list[float]:
    return [q[0], -q[1], -q[2], -q[3]]


def quat_normalize(q: list[float]) -> list[float]:
    n = sum(v * v for v in q) ** 0.5 or 1.0
    return [v / n for v in q]


class GraspSiteFK:
    """FK evaluator for grasp_site; raises on construction if the vendor
    checkout or mujoco aren't available (callers degrade to eeValid=false)."""

    def __init__(self) -> None:
        if not VENDOR_PATH.is_dir():
            raise RuntimeError(f"vendor checkout missing: {VENDOR_PATH} (see README)")
        if str(VENDOR_PATH) not in sys.path:
            sys.path.insert(0, str(VENDOR_PATH))
        import mujoco
        from i2rt.robots.utils import ArmType, GripperType, combine_arm_and_gripper_xml

        self._mujoco = mujoco
        xml_path = combine_arm_and_gripper_xml(ArmType.YAM, GripperType.LINEAR_4310)
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, GRASP_SITE)
        if self.site_id < 0:
            raise RuntimeError(f"site {GRASP_SITE!r} not found in combined model")

    def grasp_pose(self, q6: list[float]) -> tuple[list[float], list[float]]:
        """(position xyz metres, orientation wxyz quat) of grasp_site in the
        arm base frame for arm joints q6; gripper slide joints held at 0."""
        import numpy as np

        mujoco = self._mujoco
        self.data.qpos[:] = 0.0
        self.data.qpos[:6] = q6
        mujoco.mj_kinematics(self.model, self.data)
        pos = [float(v) for v in self.data.site_xpos[self.site_id]]
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, self.data.site_xmat[self.site_id])
        return pos, [float(v) for v in quat]


if __name__ == "__main__":
    fk = GraspSiteFK()
    for name, q in (("home (all zero)", [0.0] * 6), ("shoulder+elbow bent", [0.0, 1.0, 1.5, 0.0, 0.0, 0.0])):
        pos, quat = fk.grasp_pose(q)
        print(f"{name}: grasp_site xyz = {[round(v, 4) for v in pos]}  quat wxyz = {[round(v, 3) for v in quat]}")
