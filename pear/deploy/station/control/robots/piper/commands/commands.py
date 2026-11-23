from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path
from typing import TYPE_CHECKING, Any

from pear.deploy.station.control.commands import RobotCommand, RobotCommands, Smoke

if TYPE_CHECKING:
    from omegaconf import DictConfig

    from pear.deploy.station.control.joint.layout import JointLayout


class Check(RobotCommand):
    NAME = "check"
    HELP = "List SocketCAN USB serials, RealSense cameras and pending motion settings"

    def run(self) -> dict[str, Any]:
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.hardware.startup import StartupChecks

        config = self.new_robot(ActionMode.JOINT).robot_config
        return StartupChecks.inventory() | {"motion_blockers": config.motion_blockers()}


class Preflight(RobotCommand):
    NAME = "preflight"
    HELP = "Read live joint, gripper and flange feedback with motors left untouched"

    def run(self) -> dict[str, Any]:
        import time

        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.hardware.driver import PiperDriver
        from pear.deploy.station.control.robots.piper.layout import CAN_BITRATE, FIRMWARE_PROFILE

        robot = self.new_robot(ActionMode.JOINT)
        control, config = robot.control_config, robot.robot_config
        with PiperDriver(control, config) as driver:
            deadline = time.monotonic() + control.settle_timeout_s
            while True:
                try:
                    states = driver.read()
                    flanges = driver.read_flange_poses()
                    break
                except TimeoutError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(control.control_period_s)

            return {
                "firmware_profile": FIRMWARE_PROFILE,
                "can_bitrate": CAN_BITRATE,
                "arms": {
                    side: {
                        "channel": driver.arms[side].channel,
                        "adapter_serial": config.arms[side].adapter_serial,
                        "joint_angles_rad": state.position[:-1],
                        "gripper_opening": state.position[-1],
                        "flange_xyz_m_rpy_rad": flanges[side],
                    }
                    for side, state in states.items()
                },
                "motion_blockers": config.motion_blockers(),
            }


class Snapshot(RobotCommand):
    NAME = "snapshot"
    HELP = "Capture all three configured cameras simultaneously"
    DEFAULT_FRAME_COUNT = 120
    MAX_FRAME_COUNT = 18000

    @classmethod
    def add_arguments(cls, parser: argparse.ArgumentParser) -> None:
        parser.add_argument("--frames", type=int, default=cls.DEFAULT_FRAME_COUNT)

    def run(self) -> list[dict[str, Any]]:
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.hardware.cameras import RealSenseCameras

        frame_count = self.args.frames
        if not 1 <= frame_count <= self.MAX_FRAME_COUNT:
            raise ValueError(f"Use 1..{self.MAX_FRAME_COUNT} frames")
        cameras = self.new_robot(ActionMode.JOINT).robot_config.cameras
        if any(camera.serial.startswith("<") for camera in cameras):
            raise ValueError("Configure the RealSense camera serials before taking a snapshot")
        return RealSenseCameras.snapshot(
            [camera.serial for camera in cameras],
            Path(self.load_config().run_dir) / "cameras",
            frame_count,
            {camera.serial: camera.role for camera in cameras},
        )


class PiperSmoke(Smoke):
    HELP = "Enable both arms and jog one first joint out and back on real hardware"
    MAX_DELTA_RAD = 0.05
    DEFAULT_DELTA_RAD = 0.03
    NOTICE = (
        "Both followers will enable, then {side} joint 1 will jog by {delta} rad and return before disabling. "
        "Support the arms at their starting poses."
    )

    def load_config(self, extra_overrides: Sequence[str] = ()) -> DictConfig:
        """Run smoke with motor release on exit."""
        return super().load_config((*extra_overrides, "robot.disable_on_close=true"))

    @classmethod
    def add_arguments(cls, parser: argparse.ArgumentParser) -> None:
        parser.add_argument("--side", choices=("left", "right"), default="left")
        super().add_arguments(parser)
        parser.add_argument("--yes", action="store_true", help="Confirm enabling and motion on the real arms")

    def moved_joint(self, layout: JointLayout) -> tuple[str, int]:
        return self.args.side, 0


class PiperCommands(RobotCommands):
    ROBOT_CLASS_PATH = "pear.deploy.station.control.robots.piper.robot.PiperRobot"
    HELP = "Maintenance commands of the PiPER station"
    CONFIRMATION_REFUSAL = "{command} moves the real hardware; add --yes to confirm"
    COMMAND_CLASSES = (Check, Preflight, Snapshot, PiperSmoke)
