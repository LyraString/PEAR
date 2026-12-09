import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from omegaconf import OmegaConf
from pyAgxArm import AgxArmFactory
from scipy.spatial.transform import Rotation

from pear.deploy.station.cli import StationCommand
from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.motion.results import MotionStatus
from pear.deploy.station.control.robots.piper.hardware.arms import PiperArm
from pear.deploy.station.control.robots.piper.hardware.driver import PiperDriver
from pear.deploy.station.control.robots.piper.hardware.startup import StartupChecks
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.motion.actions import CartesianDelta
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
from pear.deploy.station.control.robots.piper.robot import PiperRobot

STATION = Path("examples/models/qwen3_8_27b_pear/deploy/piper_station.yaml")
START = (0.198, 1.436, -1.028, -0.919, 1.050, 1.707, 0.5)


class FeedbackArm:
    """A synchronous stand-in for the SDK on one adapter, exercising the driver's send bridge."""

    OPTIONS = SimpleNamespace(EFFECTOR=SimpleNamespace(AGX_GRIPPER="gripper"))

    def __init__(self, channel, events):
        self.channel, self.events = channel, events
        self.connected, self.enabled = False, False
        self.fail_command = None
        self.stale_frames = set()
        self.joints, self.width_m = list(START[:-1]), START[-1] * 0.1
        self.minimum_width_m = 0.0
        self.maximum_width_m = 0.1
        self._parser = SimpleNamespace()
        self.comm = SimpleNamespace(send_bus=self)

    def send(self, message, timeout=None):
        command, value = message
        if command == self.fail_command:
            raise OSError("CAN TX queue full")
        self.events.append((self.channel, command, value))

    def init_effector(self, _):
        return self

    def connect(self):
        self.connected = True

    def disconnect(self):
        self.connected = False

    def is_connected(self):
        return self.connected

    def has_comm_error(self):
        return False

    def get_context(self):
        return SimpleNamespace(get_comm=lambda: self.comm)

    def feedback(self, names, value):
        stamp = time.time()
        for name in names:
            setattr(self._parser, name, SimpleNamespace(timestamp=stamp - (1 if name in self.stale_frames else 0)))
        return SimpleNamespace(timestamp=stamp, msg=value)

    def get_joint_angles(self):
        return self.feedback(PiperArm.JOINT_FRAMES, self.joints.copy())

    def get_flange_pose(self):
        return self.feedback(PiperArm.FLANGE_FRAMES, [0.2, 0, 0.3, 0, 0, 0])

    def get_gripper_status(self):
        # Mimic the background receiver, which updates the parser before the station polls.
        self.feedback(PiperArm.JOINT_FRAMES, self.joints)
        self.feedback(PiperArm.FLANGE_FRAMES, None)
        return self.feedback((), SimpleNamespace(value=self.width_m, mode="width"))

    def set_speed_percent(self, percent):
        self.comm.send(("speed_percent", percent))

    def move_j(self, joints):
        self.comm.send(("move_j", joints))
        if self.enabled:
            self.joints = list(joints)

    def move_js(self, joints):
        self.comm.send(("joints", joints))
        self.joints = list(joints)

    def move_gripper_m(self, width, *, force):
        self.comm.send(("gripper_m", width))
        self.width_m = min(max(width, self.minimum_width_m), self.maximum_width_m)

    def enable(self):
        self.comm.send(("enable", None))
        self.enabled = True
        return True

    def get_joints_enable_status_list(self):
        return [self.enabled] * LAYOUT.joint_count

    def disable(self):
        self.comm.send(("disable", None))
        self.enabled = False
        return True

    def disable_gripper(self):
        self.comm.send(("disable_gripper", None))
        return True


@pytest.fixture
def adapters(monkeypatch, tmp_path):
    events = []
    arms = {channel: FeedbackArm(channel, events) for channel in ("testcan2", "testcan3")}
    monkeypatch.setattr(AgxArmFactory, "create_arm", lambda config: arms[config["comm"]["can"]["channel"]])
    monkeypatch.setattr(StartupChecks, "channels", lambda config: dict(zip(LAYOUT.arms, arms, strict=True)))
    monkeypatch.setattr(StartupChecks, "verify_link", lambda channel: None)
    monkeypatch.setattr("pear.deploy.station.control.joint.device_lock.DeviceLock.DIRECTORY", tmp_path)
    return arms, events


@pytest.fixture
def station_config():
    config = PiperRobot.load_config(STATION, [])
    motion = {"velocity": [1.0] * 7, "acceleration": [3.0] * 7, "jerk": [20.0] * 7}
    settings = {
        "position_tolerance": 0.02,
        "gripper_tolerance": 0.01,
        "feedback_position_tolerance": 0.02,
        "velocity_tolerance": 0.1,
        "gripper_force_n": 1.0,
        "home": {"left_pose": list(START), "right_pose": list(START), "joint_tolerance": [0.02] * 6, "limits": motion},
        "arms": {arm: {"limits": {**motion, "tracking_error": [0.15] * 7}} for arm in LAYOUT.arms},
    }
    return OmegaConf.merge(config, {"control": {"settle_window_s": 0.12}, "robot": settings})


def test_station_defaults_and_motion_preconditions(adapters, monkeypatch):
    _, events = adapters
    station = PiperRobot.load_config(STATION, [])
    config = PiperRobot(station).robot_config
    assert config.speed_percent == 20
    assert config.enable_align_max_rad == 0.17
    assert config.enable_align_speed_percent == 10
    assert config.disable_on_close is False
    assert config.motion_blockers() == []
    assert config.cameras[2].serial == "017322071360"
    assert config.gripper_force_n == 1.0
    assert config.position_tolerance == config.feedback_position_tolerance == 0.02
    assert config.gripper_tolerance == 0.03
    assert config.velocity_tolerance == 0.06
    assert config.home.left_pose == [0.044, 0.539, -0.440, 0.084, 0.122, -0.043, 0.6]
    assert config.home.right_pose == [-0.001, 0.552, -0.376, -0.080, 0.081, 0.000, 0.6]
    assert config.home.joint_tolerance == [0.03] * 6
    for limits in config.arm_limits().values():
        assert limits.velocity == config.home.limits.velocity == [0.3] * 7
        assert limits.acceleration == config.home.limits.acceleration == [0.6] * 6 + [1.2]
        assert limits.jerk == config.home.limits.jerk == [2] * 6 + [6]
        assert limits.tracking_error == [0.15] * 6 + [0.12]
    station.robot.home.left_pose = "???"
    with pytest.raises(RuntimeError, match=r"home\.left_pose is a placeholder"):
        PiperRobot(station).open()

    monkeypatch.setattr(sys, "argv", ["pear-station", "piper", "smoke", "--config", str(STATION)])
    with pytest.raises(ValueError, match="add --yes"):
        StationCommand.from_command_line().subcommand()
    assert events == []


def test_read_only_checks_every_feedback_frame(station_config, adapters):
    arms, events = adapters
    robot = PiperRobot(station_config)
    with PiperDriver(robot.control_config, robot.robot_config) as driver:
        arms["testcan3"].get_gripper_status()
        arms["testcan2"].get_gripper_status()
        assert driver.read()["left"].position == START
        assert driver.read_flange_poses()["right"] == (0.2, 0, 0.3, 0, 0, 0)
        with pytest.raises(RuntimeError, match="read-only"):
            driver.send(dict.fromkeys(LAYOUT.arms, START))

        arms["testcan2"].stale_frames.add("joint_12")
        arms["testcan2"].get_gripper_status()
        with pytest.raises(TimeoutError, match="stale joint_12"):
            driver.read()

    assert events == []
    assert all(not arm.connected for arm in arms.values())


@pytest.mark.parametrize("speed_percent", [None, 35])
def test_enable_alignment_sequence_and_write_fault_latch(station_config, adapters, speed_percent):
    arms, events = adapters
    if speed_percent is not None:
        station_config.robot.speed_percent = speed_percent
    robot = PiperRobot(station_config)
    for arm in arms.values():
        arm.get_gripper_status()
    with PiperDriver(robot.control_config, robot.robot_config, enable=True) as driver:
        expected_speed = 20 if speed_percent is None else speed_percent
        assert events == [
            ("testcan2", "speed_percent", 10),
            ("testcan3", "speed_percent", 10),
            ("testcan2", "move_j", list(START[:-1])),
            ("testcan3", "move_j", list(START[:-1])),
            ("testcan2", "enable", None),
            ("testcan3", "enable", None),
            ("testcan2", "move_j", list(START[:-1])),
            ("testcan2", "gripper_m", 0.05),
            ("testcan3", "move_j", list(START[:-1])),
            ("testcan3", "gripper_m", 0.05),
            ("testcan2", "speed_percent", expected_speed),
            ("testcan3", "speed_percent", expected_speed),
            ("testcan2", "joints", list(START[:-1])),
            ("testcan3", "joints", list(START[:-1])),
        ]

        driver.send(dict.fromkeys(LAYOUT.arms, (9, 1, -1, 0, 0, 0, 2)))
        assert events[-2:] == [("testcan3", "joints", [2.617994, 1, -1, 0, 0, 0]), ("testcan3", "gripper_m", 0.1)]
        arms["testcan3"].fail_command = "gripper_m"
        with pytest.raises(RuntimeError, match="write fault latched.*CAN TX queue full"):
            driver.send(dict.fromkeys(LAYOUT.arms, START))

        last_events = events.copy()
        with pytest.raises(RuntimeError, match="latched"):
            driver.send(dict.fromkeys(LAYOUT.arms, START))
        with pytest.raises(RuntimeError, match="latched"):
            driver.read_for_recovery()
        assert events == last_events

    assert all(arm.enabled and not arm.connected for arm in arms.values())
    assert events == last_events


@pytest.mark.parametrize("overshoot_deg", [2, 12])
def test_enable_aligns_only_small_joint_overshoot(station_config, adapters, overshoot_deg):
    arms, events = adapters
    right = arms["testcan3"]
    right.joints[1] = -np.deg2rad(overshoot_deg)
    for arm in arms.values():
        arm.get_gripper_status()
    robot = PiperRobot(station_config)
    control, config = robot.control_config, robot.robot_config

    if overshoot_deg == 12:
        with pytest.raises(ValueError, match=r"right J2:.*exceeding enable_align_max_rad"):
            PiperDriver(control, config, enable=True)
        assert events == []
    else:
        with PiperDriver(control, config, enable=True) as driver:
            assert driver.read()["right"].position[1] == 0
            assert right.enabled
            j2_targets = [
                joints[1] for channel, command, joints in events if channel == right.channel and command == "move_j"
            ]
            assert j2_targets == [0, 0]


def test_smoke_disables_both_arms_and_grippers_on_exit(adapters, monkeypatch):
    arms, events = adapters
    for arm in arms.values():
        arm.get_gripper_status()
    pose = str(list(START))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "pear-station",
            "piper",
            "smoke",
            "--config",
            str(STATION),
            "--yes",
            f"robot.home.left_pose={pose}",
            f"robot.home.right_pose={pose}",
            "robot.disable_on_close=false",
        ],
    )

    StationCommand.from_command_line().subcommand().command.run()

    for channel, arm in arms.items():
        assert not arm.enabled and not arm.connected
        assert (channel, "disable", None) in events
        assert (channel, "disable_gripper", None) in events


@pytest.mark.parametrize("speed_percent", [0, 101])
def test_rejects_out_of_range_speed_percent(station_config, speed_percent):
    station_config.robot.speed_percent = speed_percent
    with pytest.raises(ValueError, match="speed_percent"):
        PiperRobot(station_config)


def test_station_frame_and_bounded_inverse_kinematics(station_config):
    kinematics = PiperKinematics(PiperRobot(station_config).robot_config)
    straight = (0, 0, 0, 0, np.deg2rad(5), 0, 0.6)
    poses = kinematics.tool_poses(straight * 2)
    np.testing.assert_allclose(poses["left"].rpy_rad, [-np.pi / 2, 0, np.pi / 2], atol=1e-9)
    np.testing.assert_allclose(np.subtract(poses["left"].position_cm, poses["right"].position_cm), [0, 59.5, 0])
    assert kinematics.quantities(straight * 2).right_gripper.width == 6

    delta = CartesianDelta(side="left", delta_position_cm=[0.5, 0, 0], delta_rpy_rad=[0, 0, 0.015])
    target = kinematics.joint_target(START * 2, {"left": delta})
    np.testing.assert_array_equal(target[7:], START)
    start_pose, end_pose = kinematics.pose("left", START), kinematics.pose("left", target[:7])
    np.testing.assert_allclose(end_pose[:3, 3] - start_pose[:3, 3], [0.005, 0, 0], atol=5e-4)
    expected = kinematics.matrix_to_rpy(start_pose[:3, :3]) + [0, 0, 0.015]
    assert kinematics.rotation_distance(Rotation.from_euler("xyz", expected).as_matrix(), end_pose[:3, :3]) < 0.005

    unreachable = delta.model_copy(update={"delta_position_cm": [200, 0, 0]})
    with pytest.raises(UnreachablePoseError, match="left_arm"):
        kinematics.joint_target(START * 2, {"left": unreachable})


def test_ik_lift_from_recorded_pose_finds_other_wrist_branch(station_config):
    config = PiperRobot(station_config).robot_config
    kinematics = PiperKinematics(config)
    start = (1.327, 1.953, -0.573, 1.524, -0.930, -0.364, 0.0)
    delta = CartesianDelta(side="right", delta_position_cm=[0, 0, 8], delta_rpy_rad=[0, 0, 0])

    joints = kinematics.solve_arm("right", start, delta)

    assert joints[4] > 0
    limits = config.arms["right"].limits
    assert np.all(joints >= limits.lower_bounds[: LAYOUT.joint_count])
    assert np.all(joints <= limits.upper_bounds[: LAYOUT.joint_count])

    start_pose = kinematics.pose("right", start)
    goal_pose = kinematics.pose("right", (*joints, start[-1]))
    displacement = goal_pose[:3, 3] - start_pose[:3, 3]
    assert np.linalg.norm(displacement - [0, 0, 0.08]) <= config.geometry.position_residual_m
    angle_error = kinematics.rotation_distance(start_pose[:3, :3], goal_pose[:3, :3])
    assert angle_error <= config.geometry.rotation_residual_rad


def test_station_executes_cartesian_action_and_one_arm_home(station_config, adapters):
    arms, _ = adapters
    for arm in arms.values():
        arm.get_gripper_status()
    with PiperRobot(station_config) as robot:
        result = robot.execute(
            CartesianDelta(side="left", delta_position_cm=[0.5, 0, 0], delta_rpy_rad=[0, 0, 0]).model_dump(),
            timeout_s=8,
        )
        assert result.status == MotionStatus.COMPLETED, result.error
        assert result.target_reached
        home = robot.home(side="left", timeout_s=8)
        assert home["results"]["left"]["reached"]
        assert home["results"]["left"]["gripper_open"]
        assert arms["testcan3"].width_m == START[-1] * 0.1

        arms["testcan2"].minimum_width_m = 0.035
        closing = robot.execute({"type": "gripper", "side": "left", "command": "close"}, timeout_s=8)
        assert closing.status == MotionStatus.COMPLETED, closing.error
        assert closing.gripper_outcomes == {"left": "stopped_before_closed"}
        assert not closing.target_reached

        arms["testcan2"].maximum_width_m = 0.084
        opening = robot.execute({"type": "gripper", "side": "left", "command": "open"}, timeout_s=8)
        assert opening.status == MotionStatus.COMPLETED, opening.error
        assert opening.gripper_outcomes == {"left": "stopped_before_open"}
        assert not opening.target_reached
        with pytest.raises(RuntimeError, match="Home opening did not complete"):
            robot.home(side="left", timeout_s=8)


def test_unreachable_message_reports_reachable_components_and_j5_limit(station_config):
    kinematics = PiperKinematics(PiperRobot(station_config).robot_config)
    right_stuck = (0.8503, 1.9066, -1.6221, -0.2374, 1.2168, 0.9006, 0.054)
    delta = CartesianDelta(side="right", delta_position_cm=[2.0, 1.0, 1.5], delta_rpy_rad=[0.0, 0.0, 0.0])
    with pytest.raises(UnreachablePoseError) as error:
        kinematics.joint_target(START + right_stuck, {"right": delta})
    message = str(error.value)
    assert "Along the requested change it can go at most 14%" in message
    assert "wrist pitch J5 hit +70° limit (use more negative roll or turn +yaw)" in message
