from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from typing import Any

import numpy as np

from pear.deploy.station.control.joint.arm_state import ArmState
from pear.deploy.station.control.joint.config import Limits
from pear.deploy.station.control.robots.piper.layout import (
    CAN_BITRATE,
    FIRMWARE_PROFILE,
    GRIPPER_STROKE_M,
    LAYOUT,
    MODEL,
)


class PiperArm:
    """A single v189 follower, using the pinned SDK's decoder and encoder."""

    JOINT_FRAMES = ("joint_12", "joint_34", "joint_56")
    FLANGE_FRAMES = ("end_pose_xy", "end_pose_zrx", "end_pose_ryrz")
    ACK_TIMEOUT_S = 1.0
    ACK_PERIOD_S = 0.02

    def __init__(self, channel: str, limits: Limits, feedback_timeout_s: float, *, receive_only: bool) -> None:
        from pyAgxArm import AgxArmFactory, create_agx_arm_config

        self.channel = channel
        self.feedback_timeout_s = feedback_timeout_s
        self.receive_only = receive_only
        self.enable_attempted = False
        self.gripper_commanded = False
        self.last_sample: tuple[float, ArmState] | None = None

        sdk_config = create_agx_arm_config(
            robot=MODEL,
            firmeware_version=FIRMWARE_PROFILE,  # spelling of the pinned SDK API
            channel=channel,
            interface="socketcan",
            bitrate=CAN_BITRATE,
            log_level="WARNING",
        )
        presets = sdk_config["joint_limits"]
        sdk_limits = [presets[f"joint{index}"] for index in range(1, LAYOUT.joint_count + 1)]
        self.lower = np.maximum(limits.lower_bounds, [*(limit[0] for limit in sdk_limits), 0.0])
        self.upper = np.minimum(limits.upper_bounds, [*(limit[1] for limit in sdk_limits), 1.0])
        if not (np.array_equal(self.lower, limits.lower_bounds) and np.array_equal(self.upper, limits.upper_bounds)):
            raise ValueError(f"{channel}: configured limits exceed the PiPER SDK model bounds")

        self.arm = AgxArmFactory.create_arm(sdk_config)
        try:
            self.gripper = self.arm.init_effector(self.arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
            self.arm.connect()
            comm = self.arm.get_context().get_comm()

            # SDK comm.send suppresses ENOBUFS and ENETDOWN. Use its existing Python CAN bus so any failed
            # frame, including one in the middle of a multi-frame command, reaches the bimanual driver.
            def send_frame(message: Any, timeout: float | None = None) -> None:
                if self.receive_only:
                    raise RuntimeError(f"{channel}: read-only PiPER connection")
                if comm.send_bus is None:
                    raise ConnectionError(f"{channel}: CAN send bus is closed")
                comm.send_bus.send(message, timeout=0)

            comm.send = send_frame
        except BaseException:
            self.arm.disconnect()
            raise

    def read(self) -> ArmState:
        """Read the joint angles and normalized gripper opening with the age of the oldest frame."""
        self.check_connection()
        joint_frames = self.feedback_frames(self.JOINT_FRAMES)
        joints = self.arm.get_joint_angles()
        grip = self.gripper.get_gripper_status()
        wall_time, monotonic_time = time.time(), time.monotonic()
        stamp = min(
            self.oldest_stamp(joints, joint_frames, wall_time),
            self.checked_stamp(grip, "gripper feedback", wall_time),
        )
        if grip.msg.mode != "width":
            raise ValueError(f"{self.channel}: expected PiPER gripper width mode, got {grip.msg.mode}")
        position = tuple(float(value) for value in (*joints.msg, grip.msg.value / GRIPPER_STROKE_M))
        LAYOUT.arm_vector(position)
        if self.last_sample is not None:
            previous_stamp, previous_state = self.last_sample
            if stamp == previous_stamp:
                return previous_state
            if stamp < previous_stamp:
                raise RuntimeError(f"{self.channel}: PiPER feedback timestamp went backwards")
            velocity = tuple(
                (current - previous) / (stamp - previous_stamp)
                for current, previous in zip(position, previous_state.position, strict=True)
            )
        else:
            velocity = (0.0,) * LAYOUT.coordinate_count

        sampled_at = monotonic_time - max(0.0, wall_time - stamp)
        state = ArmState(position, velocity, sampled_at, sample_id=round(stamp * 1_000_000_000))
        state.check(LAYOUT)
        self.last_sample = (stamp, state)
        return state

    def read_flange_pose(self) -> tuple[float, ...]:
        """Read the controller flange feedback in this arm's base frame, in meters and radians."""
        self.check_connection()
        frames = self.feedback_frames(self.FLANGE_FRAMES)
        flange = self.arm.get_flange_pose()
        self.oldest_stamp(flange, frames, time.time())
        values = tuple(float(value) for value in flange.msg)
        if len(values) != 6 or not all(math.isfinite(value) for value in values):
            raise ValueError(f"{self.channel}: expected six finite flange coordinates")
        return values

    def feedback_frames(self, names: tuple[str, ...]) -> dict[str, Any]:
        # Read constituent frames before the SDK assembles its aggregate.
        return {name: getattr(self.arm._parser, name, None) for name in names}

    def oldest_stamp(self, aggregate: Any, frames: dict[str, Any], wall_time: float) -> float:
        # The aggregate can contain default zeros with only the final pair's timestamp.
        return min(
            self.checked_stamp(aggregate, "aggregate feedback", wall_time),
            *(self.checked_stamp(frame, name, wall_time) for name, frame in frames.items()),
        )

    def checked_stamp(self, message: Any, name: str, wall_time: float) -> float:
        if message is None:
            raise TimeoutError(f"{self.channel}: missing {name}")
        stamp = float(message.timestamp)
        age = wall_time - stamp
        if not math.isfinite(stamp) or stamp <= 0 or not -0.001 <= age <= self.feedback_timeout_s:
            raise TimeoutError(f"{self.channel}: stale {name} (age={age:.4f}s)")
        return stamp

    def check_connection(self) -> None:
        if not self.arm.is_connected() or self.arm.has_comm_error():
            raise ConnectionError(f"{self.channel}: PiPER CAN connection failed: {self.arm.get_comm_error()}")

    def target(self, coordinates: Sequence[float]) -> list[float]:
        """Validate and clamp one complete target before any arm sends it."""
        return np.clip(LAYOUT.arm_vector(coordinates), self.lower, self.upper).tolist()

    def set_speed_percent(self, percent: int) -> None:
        """Set the speed field in the SDK's mode frame before sending joint targets."""
        self.arm.set_speed_percent(percent)

    def send_joints(self, target: list[float], *, planned: bool = False) -> None:
        move = self.arm.move_j if planned else self.arm.move_js
        move(target[: LAYOUT.joint_count])

    def send_gripper(self, target: list[float], force_n: float) -> None:
        self.gripper_commanded = True
        self.gripper.move_gripper_m(target[-1] * GRIPPER_STROKE_M, force=force_n)

    def enable(self) -> None:
        self.enable_attempted = True
        self.wait_for_ack(self.arm.enable, "enable joints")

    def check_enabled(self) -> None:
        if not self.enable_attempted or not all(self.arm.get_joints_enable_status_list()):
            raise RuntimeError(f"{self.channel}: PiPER joint motors are not enabled")

    def close(self, *, disable: bool = False) -> None:
        """Disconnect CAN, optionally releasing the joints and gripper first."""
        errors = []
        try:
            if disable and self.enable_attempted:
                try:
                    self.wait_for_ack(self.arm.disable, "disable joints")
                except Exception as error:
                    errors.append(error)
            if disable and self.gripper_commanded:
                try:
                    self.wait_for_ack(self.gripper.disable_gripper, "disable gripper")
                except Exception as error:
                    errors.append(error)
        finally:
            self.arm.disconnect()

        if errors:
            raise RuntimeError(f"{self.channel}: " + "; ".join(str(error) for error in errors)) from errors[0]

    def wait_for_ack(self, request: Callable[[], bool], operation: str) -> None:
        deadline = time.monotonic() + self.ACK_TIMEOUT_S
        while not request():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{self.channel}: {operation} timed out")
            time.sleep(self.ACK_PERIOD_S)
