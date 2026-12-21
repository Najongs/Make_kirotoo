"""Observation / action interface for a learned walking policy.

The joint order is the order of `joints:` in the YAML file, so a simulator can use
the same order. Angles are radians in the robot convention (after direction and
zero offset), the same convention as the MuJoCo joints.
"""

from __future__ import annotations

import json
import os
import time
from typing import Dict, List, Optional, Sequence

from .robot import Robot


class NullImu:
    """No IMU: read() returns None.

    With the bridge firmware robot/firmware/opencr_bridge_imu on the OpenCR, use
    kitoru_hw.opencr_imu.OpenCRImu instead (same read() interface).
    """

    def read(self) -> Optional[Dict[str, Sequence[float]]]:
        return None


class TimingLog:
    """Seconds spent per part of a cycle (servo sync read, IMU read): count, mean, max."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.stats: Dict[str, List[float]] = {}  # key: [count, total, max]

    def add(self, key: str, seconds: float):
        s = self.stats.setdefault(key, [0, 0.0, 0.0])
        s[0] += 1
        s[1] += seconds
        s[2] = max(s[2], seconds)

    def summary(self) -> Dict[str, Dict[str, float]]:
        return {k: {"count": int(c), "mean_ms": t / c * 1000 if c else 0.0, "max_ms": m * 1000}
                for k, (c, t, m) in self.stats.items()}


# Observation age budget (sensor read start -> target write). The get-up policy (kitoru-rl getup_t44_s1, deployed until 12-01; t105_s1 until 12-03; now getup_t122_s0) stands
# 99.6 % with observations one 20 ms step old, 83 % at 40 ms, 36-37 % at 60 ms [sim, kitoru-rl 98fbe2c getup.md].
OBS_AGE_BUDGET_S = 0.020


def policy_joint_order(deploy_dir: str) -> List[str]:
    """Joint order a kitoru-rl deploy bundle was trained with (`obs_layout_check.json` "joint_order")."""
    path = os.path.join(deploy_dir, "obs_layout_check.json")
    with open(path, encoding="utf-8") as file:
        order = json.load(file).get("joint_order")
    if not order:
        raise ValueError(f"{path}: no joint_order; give the order by hand from the bundle's DEPLOY.md")
    return list(order)


def check_joint_order(table: Sequence[str], policy: Sequence[str]):
    """Raise if the joint table and the policy do not list the same joints in the same order."""
    table, policy = list(table), list(policy)
    if table == policy:
        return
    problems = []
    missing = [n for n in policy if n not in table]
    extra = [n for n in table if n not in policy]
    if missing:
        problems.append(f"not in table: {', '.join(missing)}")
    if extra:
        problems.append(f"not in policy: {', '.join(extra)}")
    if not problems and len(table) != len(policy):
        problems.append(f"{len(table)} joints in table, {len(policy)} in policy (a name is repeated)")
    if not problems:
        moved = [f"#{i} table {a} / policy {b}" for i, (a, b) in enumerate(zip(table, policy)) if a != b]
        problems.append(f"different order at {', '.join(moved[:3])}")
    raise ValueError("joint table does not match the policy: " + "; ".join(problems)
                     + " (v24 policies need config/joints_v24.yaml)")


class PolicyIO:
    def __init__(self, robot: Robot, imu=None, clip_to_work: bool = True, max_step_rad: Optional[float] = None,
                 policy_joints: Optional[Sequence[str]] = None):
        """policy_joints: the policy's joint order (policy_joint_order(<deploy dir>) or the list in its DEPLOY.md).
        If given and it differs from the YAML order, this raises before anything is read or written.

        max_step_rad: per-command jump guard for this policy. None = the robot default (safety.max_step_deg).

        The get-up policy needs math.inf: it jumps targets end to end on purpose, and a 7 deg guard drops
        get-up from 99.8-100 % to 77-78 % [sim, kitoru-rl docs/branches/getup.md 796dcb5]. The walk policy
        is unaffected by 7 deg. Feed the policy's own raw action (not the clipped target) back into its
        observation either way.
        """
        if policy_joints is not None:
            check_joint_order(robot.joints, policy_joints)
        self.robot = robot
        self.imu = imu or NullImu()
        self.clip_to_work = clip_to_work
        self.max_step_rad = max_step_rad
        self.joint_names: List[str] = list(robot.joints)
        self.timing = TimingLog()
        self._obs_t0: Optional[float] = None
        self.obs_age_budget_s = OBS_AGE_BUDGET_S
        self.late_cycles = 0  # act() calls whose observation was older than obs_age_budget_s

    def observe(self) -> Dict[str, object]:
        """One synchronous sample: q, dq in joint order and the IMU (None if not wired).

        obs["timing"] has the seconds of this cycle's servo read and IMU read; self.timing
        keeps count / mean / max over the run (print self.timing.summary()).
        """
        stamp = time.monotonic()
        t0 = time.perf_counter()
        self._obs_t0 = t0
        state = self.robot.read_state(self.joint_names)
        t1 = time.perf_counter()
        imu = self.imu.read()
        t2 = time.perf_counter()
        self.timing.add("servo_read", t1 - t0)
        self.timing.add("imu_read", t2 - t1)
        return {
            "time": stamp,
            "joint_names": self.joint_names,
            "q": [state[n]["position_rad"] for n in self.joint_names],
            "dq": [state[n]["velocity_rad_s"] for n in self.joint_names],
            # OpenCRImu: {"gravity_b", "ang_vel_b", "acc_b", "quat", "gyro", "roll_pitch", ...}; NullImu: None
            "imu": imu,
            "timing": {"servo_read_s": t1 - t0, "imu_read_s": t2 - t1},
        }

    def act(self, q_target: Sequence[float]) -> List[str]:
        """Write target angles in joint order. Returns the joints that were clipped."""
        if len(q_target) != len(self.joint_names):
            raise ValueError(f"expected {len(self.joint_names)} targets, got {len(q_target)}")
        if self._obs_t0 is not None:  # sensor read start -> this write: what the policy's observation delay is
            age = time.perf_counter() - self._obs_t0
            self.timing.add("obs_age", age)
            if age > self.obs_age_budget_s:
                self.late_cycles += 1
            self._obs_t0 = None
        return self.robot.command_positions(dict(zip(self.joint_names, q_target)), use_work=self.clip_to_work,
                                            max_step_rad=self.max_step_rad)
