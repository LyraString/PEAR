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
    MAX_IK_EVALUATIONS = 100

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
                failures.append(f"{arm}_arm: the target is out of reach (up to {math.floor(100 * fraction)}%)")
                continue
            goal[arm] = (*joints, LAYOUT.gripper_value(measured[arm]))

        if failures:
            raise UnreachablePoseError(". ".join(failures))
        return np.array(LAYOUT.join(goal))

    def solve_arm(self, arm: str, start: Sequence[float], delta: CartesianDelta, fraction: float = 1.0) -> np.ndarray:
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
        initial = np.clip(start[: LAYOUT.joint_count], lower, upper)
        result = least_squares(residual, initial, bounds=(lower, upper), max_nfev=self.MAX_IK_EVALUATIONS)
        if np.linalg.norm(result.fun[:3]) > 1 or np.linalg.norm(result.fun[3:]) > 1:
            raise UnreachablePoseError(f"{arm}: IK residual exceeds the station's position or orientation tolerance")
        return result.x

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
