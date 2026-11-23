from enum import StrEnum
from typing import Any

import numpy as np

from pear.deploy.station.control.joint.arm_state import ArmState
from pear.deploy.station.control.joint.config import ControlConfig
from pear.deploy.station.control.joint.operations import GripperEndpointTimeout, GripperOperation
from pear.deploy.station.control.joint.stability import SampleWindow
from pear.deploy.station.control.joint.trajectory import CommandSample
from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.layout import LAYOUT


class GripperOutcome(StrEnum):
    OPEN = "open"
    CLOSED_WITHOUT_CONFIRMED_OBJECT = "closed_without_confirmed_object"
    STOPPED_BEFORE_CLOSED = "stopped_before_closed"


class PiperGripperOperation(GripperOperation):
    """Move to the requested endpoints and judge arrival from measured width."""

    def __init__(
        self,
        control_config: ControlConfig,
        robot_config: PiperConfig,
        targets: dict[str, tuple[float, ...]],
        states: dict[str, ArmState],
        gripper_request: dict[str, bool],
    ) -> None:
        super().__init__(control_config, robot_config, dict(gripper_request))
        self.indices = dict(zip(LAYOUT.arms, LAYOUT.gripper_indices, strict=True))
        self.profiles = {
            arm: self.new_profile(arm, float(np.clip(LAYOUT.gripper_value(targets[arm]), 0, 1)))
            for arm in self.opens_by_arm
        }
        self.endpoint_times: dict[str, float] = {}
        self.outcomes: dict[str, str] = {}
        self.blocked_gripper_openings = {}
        self.readings = {
            arm: {"initial_opening": LAYOUT.gripper_value(states[arm].position)} for arm in self.opens_by_arm
        }
        self.rest_windows = {
            arm: SampleWindow(control_config, control_config.settle_window_s)
            for arm, opens in self.opens_by_arm.items()
            if not opens
        }
        self.updates_sent = 0

    def advance(self, now: float, states: dict[str, ArmState], targets: dict[str, tuple[float, ...]]) -> CommandSample:
        position = np.array(LAYOUT.join(targets), dtype=float)
        velocity, acceleration = np.zeros_like(position), np.zeros_like(position)
        for arm, profile in self.profiles.items():
            state = states[arm]
            opening = LAYOUT.gripper_value(state.position)
            self.readings[arm]["final_opening"] = opening
            if arm in self.outcomes:
                continue

            index = self.indices[arm]
            candidate, velocity[index], acceleration[index], finished = profile.advance()
            if finished:
                candidate = profile.endpoint
                self.endpoint_times.setdefault(arm, now)
                self.judge_endpoint(arm, state, opening, now)
            position[index] = candidate
            profile.accept(candidate)

        self.updates_sent += 1
        complete = len(self.outcomes) == len(self.profiles)
        return CommandSample(position, velocity, acceleration, complete, requested_target=position)

    def judge_endpoint(self, arm: str, state: ArmState, opening: float, now: float) -> None:
        opens = self.opens_by_arm[arm]
        tolerance = self.robot_config.gripper_tolerance
        if abs(opening - self.profiles[arm].endpoint) <= tolerance:
            self.outcomes[arm] = GripperOutcome.OPEN if opens else GripperOutcome.CLOSED_WITHOUT_CONFIRMED_OBJECT
            return

        if not opens:
            control = self.control_config
            window = self.rest_windows[arm]
            window.add(state.sampled_monotonic_s, state.sample_id, opening)
            samples = window.samples
            if SampleWindow.is_complete(samples, control.settle_window_s, control.rate_hz) and (
                float(np.ptp([sample.value for sample in samples])) <= tolerance
            ):
                self.outcomes[arm] = GripperOutcome.STOPPED_BEFORE_CLOSED
                self.blocked_gripper_openings[arm] = opening
                return

        if now - self.endpoint_times[arm] > self.control_config.settle_timeout_s:
            direction = "opening" if opens else "closing"
            raise GripperEndpointTimeout(f"{arm}: {direction} endpoint was not reached")

    def report(self) -> dict[str, Any]:
        return {"grippers": self.readings, "outcomes": dict(self.outcomes), "updates_sent": self.updates_sent}
