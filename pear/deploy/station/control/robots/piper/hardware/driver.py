from __future__ import annotations

import logging
import time
from collections.abc import Callable
from contextlib import ExitStack
from types import TracebackType

from pear.deploy.station.control.joint.arm_state import ArmState
from pear.deploy.station.control.joint.config import ControlConfig
from pear.deploy.station.control.joint.device_lock import DeviceLock
from pear.deploy.station.control.joint.driver import JointDriver
from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
from pear.deploy.station.control.joint.stability import StabilityWindow
from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.hardware.arms import PiperArm
from pear.deploy.station.control.robots.piper.hardware.startup import StartupChecks
from pear.deploy.station.control.robots.piper.layout import LAYOUT

logger = logging.getLogger(__name__)


class PiperDriver(JointDriver):
    """One PiPER hardware session for both followers. Opening defaults to receiving feedback only."""

    def __init__(self, control_config: ControlConfig, robot_config: PiperConfig, *, enable: bool = False) -> None:
        self.control_config = control_config
        self.robot_config = robot_config
        self.receive_only = not enable
        self.fault: str | None = None
        self.is_closed = False
        self.resources = ExitStack()
        self.arms: dict[str, PiperArm] = {}
        if enable:
            robot_config.require_commissioned()

        channels = StartupChecks.channels(robot_config)
        try:
            lock = DeviceLock("pear-piper", channels.values())
            self.resources.callback(lock.close)
            for channel in channels.values():
                StartupChecks.verify_link(channel)
            for side, channel in channels.items():
                arm = PiperArm(
                    channel,
                    robot_config.arms[side].limits,
                    control_config.state_timeout_s,
                    receive_only=self.receive_only,
                )
                self.resources.callback(arm.close, disable=robot_config.disable_on_close)
                self.arms[side] = arm
            if enable:
                self.enable_from_feedback()
        except BaseException:
            try:
                self.close()
            except Exception:
                logger.exception("Failed to release PiPER hardware after startup failed")
            raise

    def __enter__(self) -> PiperDriver:
        return self

    def __exit__(
        self, exc_type: type[BaseException] | None, exc: BaseException | None, traceback: TracebackType | None
    ) -> None:
        self.close()

    def read(self) -> dict[str, ArmState]:
        if self.is_closed:
            raise RuntimeError("PiPER driver is closed")
        return {side: arm.read() for side, arm in self.arms.items()}

    def read_for_recovery(self) -> dict[str, ArmState]:
        self.require_writable()
        return self.read()

    def read_flange_poses(self) -> dict[str, tuple[float, ...]]:
        if self.is_closed:
            raise RuntimeError("PiPER driver is closed")
        return {side: arm.read_flange_pose() for side, arm in self.arms.items()}

    def send(
        self,
        targets: dict[str, tuple[float, ...]],
        velocities: dict[str, tuple[float, ...]] | None = None,
        *,
        planned: bool = False,
    ) -> None:
        self.require_writable()
        if set(targets) != set(LAYOUT.arms):
            raise ValueError("PiPER targets must include both followers")
        bounded = {side: arm.target(targets[side]) for side, arm in self.arms.items()}
        # Verify both followers and fully validate the targets before the first frame.
        self.read()

        try:
            for side, arm in self.arms.items():
                arm.send_joints(bounded[side], planned=planned)
                arm.send_gripper(bounded[side], self.robot_config.gripper_force_n)
        except Exception as error:
            self.fault = f"{side}: {type(error).__name__}: {error}"
            raise RuntimeError(f"PiPER write fault latched: {self.fault}") from error

    def require_writable(self) -> None:
        if self.is_closed:
            raise RuntimeError("PiPER driver is closed")
        if self.receive_only:
            raise RuntimeError("PiPER connection is read-only")
        if self.fault is not None:
            raise RuntimeError(f"PiPER write fault is latched; reconnect the station: {self.fault}")
        for arm in self.arms.values():
            arm.check_connection()
            arm.check_enabled()

    def enable_from_feedback(self) -> None:
        """Bring both followers inside their feedback bounds before handing off to streamed control."""
        config, control = self.robot_config, self.control_config
        limits = config.joint_limits()
        states = self._wait_for_feedback("PiPER enable timed out waiting for fresh feedback")
        bounded = {side: arm.target(states[side].position) for side, arm in self.arms.items()}
        for side, state in states.items():
            measured = LAYOUT.joint_values(state.position)
            targets = LAYOUT.joint_values(bounded[side])
            for index, (position, target) in enumerate(zip(measured, targets, strict=True), 1):
                overshoot = abs(position - target)
                if overshoot > config.enable_align_max_rad + limits.EPSILON:
                    raise ValueError(
                        f"{side} J{index}: {position:.3f} rad is {overshoot:.3f} rad outside the joint limit "
                        f"({target:.3f} rad), exceeding enable_align_max_rad ({config.enable_align_max_rad:.3f} rad)"
                    )

        for arm in self.arms.values():
            arm.set_speed_percent(config.enable_align_speed_percent)
        for side, arm in self.arms.items():
            arm.send_joints(bounded[side], planned=True)
        for arm in self.arms.values():
            arm.enable()
        self.send({side: tuple(target) for side, target in bounded.items()}, planned=True)

        def check_bounds(states: dict[str, ArmState]) -> None:
            positions = LAYOUT.join({side: state.position for side, state in states.items()})
            limits.check_positions(positions, LAYOUT, limits.feedback_tolerance)

        def aligned(states: dict[str, ArmState]) -> bool:
            try:
                check_bounds(states)
            except ValueError:
                return False
            return True

        self._wait_for_feedback("PiPER enable alignment timed out waiting for feedback within bounds", aligned)
        for arm in self.arms.values():
            arm.set_speed_percent(config.speed_percent)
        for side, arm in self.arms.items():
            arm.send_joints(bounded[side])

        window = StabilityWindow(
            control, config, duration_s=control.settle_window_s, is_strict=True, checks_velocity_rms=True
        )

        def settled(states: dict[str, ArmState]) -> bool:
            check_bounds(states)
            now = time.monotonic()
            return window.add({"arms": {side: state.feedback(now) for side, state in states.items()}})

        self._wait_for_feedback(LAYOUT.texts.unsettled_start, settled)

    def _wait_for_feedback(
        self, message: str, ready: Callable[[dict[str, ArmState]], bool] | None = None
    ) -> dict[str, ArmState]:
        """Wait for fresh feedback satisfying one startup step."""
        control = self.control_config

        def attempt() -> tuple[bool, dict[str, ArmState] | TimeoutError]:
            try:
                states = self.read()
            except TimeoutError as error:
                return False, error
            return ready is None or ready(states), states

        def timeout(last_result: dict[str, ArmState] | TimeoutError) -> TimeoutError:
            if isinstance(last_result, TimeoutError):
                return TimeoutError(f"{message}: {last_result}")
            return TimeoutError(message)

        return SnapshotCheck.poll(attempt, control.control_period_s, control.settle_timeout_s, timeout)

    def close(self) -> None:
        if not self.is_closed:
            self.is_closed = True
            self.resources.close()


class EnabledPiperDriver(PiperDriver):
    """The station's normal control-loop driver explicitly opens a motion session."""

    def __init__(self, control_config: ControlConfig, robot_config: PiperConfig) -> None:
        super().__init__(control_config, robot_config, enable=True)
