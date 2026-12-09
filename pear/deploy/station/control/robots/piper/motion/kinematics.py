from __future__ import annotations

import math
from collections.abc import Sequence
from functools import partial
from typing import NamedTuple

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from pear.deploy.station.control.motion.kinematics import BaseKinematics, UnreachablePoseError
from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.formats import ARM_QUANTITIES, DECIMALS
from pear.deploy.station.control.robots.piper.layout import GRIPPER_STROKE_M, LAYOUT, MODEL
from pear.deploy.station.control.robots.piper.motion.actions import CartesianDelta, ModelState


class ToolPose(NamedTuple):
    """A tool pose in station coordinates, in centimeters and fixed-axis XYZ radians."""

    position_cm: list[float]
    rpy_rad: list[float]


class PiperKinematics(BaseKinematics):
    """Offline SDK MDH forward kinematics and bounded inverse kinematics."""

    # Tool x is flange +Y (finger travel), tool y is flange +X, and tool z points back along flange -Z.
    # For a level forward flange with +Z along station +X, this maps to RPY (-pi/2, 0, pi/2).
    FLANGE_TO_TOOL_ROTATION = np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]])
    GIMBAL_MARGIN = 1e-9
    MAX_IK_EVALUATIONS = 150
    LIMIT_MARGIN_RAD = 0.025
    JOINT_LABELS = (
        "base yaw J1",
        "shoulder J2",
        "elbow J3",
        "wrist twist J4",
        "wrist pitch J5",
        "wrist roll J6",
    )

    def __init__(self, robot_config: PiperConfig) -> None:
        from pyAgxArm.utiles.mdh_kinematics import fk_from_mdh, get_mdh

        self.robot_config = robot_config
        self.geometry = robot_config.geometry
        self.mdh = list(get_mdh(MODEL))
        self.forward = fk_from_mdh

    def pose(self, arm: str, arm_positions: Sequence[float]) -> np.ndarray:
        """Return the tool transform in station coordinates, in meters."""
        coordinates = LAYOUT.arm_vector(arm_positions)
        flange = self.forward(self.mdh, coordinates[: LAYOUT.joint_count].tolist())
        return self.transform_flange(arm, flange)

    def transform_flange(self, arm: str, flange_pose: Sequence[float]) -> np.ndarray:
        """Apply the base translation, the local TCP offset, and the fixed tool rotation."""
        side = 1 if LAYOUT.arms.index(arm) == 0 else -1
        base = np.array([0.0, side * self.geometry.base_spacing_m / 2, 0.0])
        flange_rotation = Rotation.from_euler("xyz", flange_pose[3:]).as_matrix()
        tool = np.eye(4)
        tool[:3, 3] = np.asarray(flange_pose[:3]) + base + flange_rotation[:, 2] * self.geometry.tool_offset_m
        tool[:3, :3] = flange_rotation @ self.FLANGE_TO_TOOL_ROTATION
        return tool

    def tool_poses(self, joint_positions: Sequence[float]) -> dict[str, ToolPose]:
        """Return the two tools' XYZ in centimeters and their fixed-axis XYZ RPY in radians."""
        poses = {}
        for arm, coordinates in LAYOUT.split(LAYOUT.vector(joint_positions)).items():
            transform = self.pose(arm, coordinates)
            poses[arm] = ToolPose((100 * transform[:3, 3]).tolist(), self.matrix_to_rpy(transform[:3, :3]).tolist())
        return poses

    def quantities(self, joint_positions: Sequence[float]) -> ModelState:
        """Return the rounded fields the model reads, including measured gripper width in centimeters."""
        poses = self.tool_poses(joint_positions)
        values = {}
        for arm, coordinates in LAYOUT.split(joint_positions).items():
            pose = poses[arm]
            values[f"{arm}_arm"] = {
                name: round(value, DECIMALS[name]) + 0.0
                for name, value in zip(ARM_QUANTITIES, (*pose.position_cm, *pose.rpy_rad), strict=True)
            }
            width = float(np.clip(LAYOUT.gripper_value(coordinates), 0, 1)) * GRIPPER_STROKE_M * 100
            values[f"{arm}_gripper"] = {"width": round(width, DECIMALS["width"])}
        return ModelState.model_validate(values)

    def joint_target(self, joint_positions: Sequence[float], arm_deltas: dict[str, CartesianDelta]) -> np.ndarray:
        """Solve all requested arms before returning a joint target."""
        measured = LAYOUT.split(LAYOUT.vector(joint_positions))
        goal = dict(measured)
        failures = []
        for arm, delta in arm_deltas.items():
            if delta.side != arm:
                raise ValueError(f"{arm}: Cartesian delta targets {delta.side}")
            if np.max(np.abs(delta.delta_rpy_rad)) > self.geometry.max_rotation_rad:
                raise ValueError(f"{arm}: RPY rotation exceeds offline planning bound")
            if not (any(delta.delta_position_cm) or any(delta.delta_rpy_rad)):
                continue
            try:
                joints = self.solve_arm(arm, measured[arm], delta)
            except UnreachablePoseError:
                fraction = self.reachable_fraction(partial(self.solve_arm, arm, measured[arm], delta))
                failures.append(self.unreachable_message(arm, measured[arm], delta, fraction))
                continue
            goal[arm] = (*joints, LAYOUT.gripper_value(measured[arm]))

        if failures:
            raise UnreachablePoseError(". ".join(failures))
        return np.array(LAYOUT.join(goal))

    def solve_arm(self, arm: str, start: Sequence[float], delta: CartesianDelta, fraction: float = 1.0) -> np.ndarray:
        """Solve from the current pose first, then try alternative wrist bends if needed."""
        geometry = self.geometry
        target = self.pose(arm, start)
        target_position = target[:3, 3] + np.asarray(delta.delta_position_cm) * fraction / 100
        target_rpy = self.matrix_to_rpy(target[:3, :3]) + np.asarray(delta.delta_rpy_rad) * fraction
        target_rotation = Rotation.from_euler("xyz", target_rpy).as_matrix()
        opening = LAYOUT.gripper_value(start)

        def residual(joints: np.ndarray) -> np.ndarray:
            pose = self.pose(arm, (*joints, opening))
            position_error = pose[:3, 3] - target_position
            rotation_error = Rotation.from_matrix(target_rotation.T @ pose[:3, :3]).as_rotvec()
            return np.r_[position_error / geometry.position_residual_m, rotation_error / geometry.rotation_residual_rad]

        limits = self.robot_config.arms[arm].limits
        lower = np.asarray(limits.lower_bounds[: LAYOUT.joint_count])
        upper = np.asarray(limits.upper_bounds[: LAYOUT.joint_count])
        start_joints = np.asarray(start[: LAYOUT.joint_count])
        initial = np.clip(start_joints, lower, upper)

        def solve(seed: np.ndarray) -> np.ndarray | None:
            result = least_squares(residual, seed, bounds=(lower, upper), max_nfev=self.MAX_IK_EVALUATIONS)
            if np.linalg.norm(result.fun[:3]) <= 1 and np.linalg.norm(result.fun[3:]) <= 1:
                return result.x
            return None

        solution = solve(initial)
        if solution is not None:
            return solution

        j4, j5, j6 = initial[3:]
        bend = max(abs(j5), 0.5)
        # A half-turn of J4 and J6 with J5 reversed represents the other wrist branch.
        flipped_j4 = (j4 + math.tau) % math.tau - math.pi
        flipped_j6 = (j6 + math.tau) % math.tau - math.pi
        wrist_seeds = (
            (flipped_j4, -j5, flipped_j6),
            (j4, -math.copysign(bend, j5), j6),
            (0.0, bend, 0.0),
            (0.0, -bend, 0.0),
        )
        candidates = []
        for wrist in wrist_seeds:
            seed = np.clip(np.r_[initial[:3], wrist], lower, upper)
            solution = solve(seed)
            if solution is not None:
                candidates.append(solution)

        if candidates:
            return min(candidates, key=lambda joints: float(np.linalg.norm(joints - start_joints)))
        raise UnreachablePoseError(f"{arm}: IK residual exceeds the station's position or orientation tolerance")

    def unreachable_message(
        self, arm: str, start: Sequence[float], delta: CartesianDelta, fraction: float
    ) -> str:
        """Describe the reachable fraction along ``delta`` and any saturated joint limit at that boundary."""
        requested_changes = [*delta.delta_position_cm, *delta.delta_rpy_rad]
        changes = ", ".join(
            f"{name} {self.truncated_text(fraction * value, DECIMALS[name])} of {value:+g}"
            for name, value in zip(ARM_QUANTITIES, requested_changes, strict=True)
            if value
        )
        percent = math.floor(100 * fraction)
        reach = f"at most {percent}% ({changes})" if changes else f"at most {percent}%"
        bottleneck = self.diagnose_limit(arm, start, delta, fraction)
        suffix = f"; bottleneck: {bottleneck}" if bottleneck else ""
        return f"{arm}_arm: the target is out of reach. Along the requested change it can go {reach}{suffix}"

    def diagnose_limit(self, arm: str, start: Sequence[float], delta: CartesianDelta, fraction: float) -> str:
        """Identify which joint bound stops progress just past ``fraction``."""
        limits = self.robot_config.arms[arm].limits
        lower = np.asarray(limits.lower_bounds[: LAYOUT.joint_count])
        upper = np.asarray(limits.upper_bounds[: LAYOUT.joint_count])
        try:
            boundary = (
                self.solve_arm(arm, start, delta, fraction)
                if fraction > 0
                else np.clip(start[: LAYOUT.joint_count], lower, upper)
            )
        except UnreachablePoseError:
            boundary = np.clip(start[: LAYOUT.joint_count], lower, upper)

        probe_fraction = min(1.0, fraction + 0.15)
        target = self.pose(arm, start)
        target_position = target[:3, 3] + np.asarray(delta.delta_position_cm) * probe_fraction / 100
        target_rpy = self.matrix_to_rpy(target[:3, :3]) + np.asarray(delta.delta_rpy_rad) * probe_fraction
        target_rotation = Rotation.from_euler("xyz", target_rpy).as_matrix()
        opening = LAYOUT.gripper_value(start)
        geometry = self.geometry

        def residual(joints: np.ndarray) -> np.ndarray:
            pose = self.pose(arm, (*joints, opening))
            position_error = (pose[:3, 3] - target_position) / geometry.position_residual_m
            rotation_error = Rotation.from_matrix(target_rotation.T @ pose[:3, :3]).as_rotvec() / (
                geometry.rotation_residual_rad
            )
            return np.r_[position_error, rotation_error]

        probe = least_squares(
            residual,
            np.clip(boundary, lower, upper),
            bounds=(lower, upper),
            max_nfev=self.MAX_IK_EVALUATIONS,
        )
        hits = []
        for idx, label in enumerate(self.JOINT_LABELS):
            hit_lower = (
                abs(probe.x[idx] - lower[idx]) <= self.LIMIT_MARGIN_RAD
                or abs(boundary[idx] - lower[idx]) <= self.LIMIT_MARGIN_RAD
            )
            hit_upper = (
                abs(probe.x[idx] - upper[idx]) <= self.LIMIT_MARGIN_RAD
                or abs(boundary[idx] - upper[idx]) <= self.LIMIT_MARGIN_RAD
            )
            if not (hit_lower or hit_upper):
                continue
            bound_deg = round(math.degrees(lower[idx] if hit_lower else upper[idx]))
            if idx == 4 and hit_upper:
                inward_yaw = "+yaw" if arm == "right" else "-yaw"
                hits.append(f"{label} hit {bound_deg:+d}° limit (use more negative roll or turn {inward_yaw})")
            elif idx == 4:
                hits.append(f"{label} hit {bound_deg:+d}° limit (adjust roll or yaw)")
            else:
                hits.append(f"{label} hit {bound_deg:+d}° limit")
        return ", ".join(hits)

    @classmethod
    def matrix_to_rpy(cls, rotation: np.ndarray) -> np.ndarray:
        """Return fixed-axis XYZ roll, pitch and yaw, keeping roll zero at gimbal lock."""
        sin_pitch = float(np.clip(-rotation[2, 0], -1, 1))
        pitch = math.asin(sin_pitch)
        if abs(sin_pitch) < 1 - cls.GIMBAL_MARGIN:
            return np.array(
                [math.atan2(rotation[2, 1], rotation[2, 2]), pitch, math.atan2(rotation[1, 0], rotation[0, 0])]
            )
        return np.array([0.0, pitch, math.atan2(-rotation[0, 1], rotation[1, 1])])
