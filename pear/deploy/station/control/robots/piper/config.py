import math
from dataclasses import dataclass
from numbers import Real
from typing import Any

from omegaconf import MISSING

from pear.deploy.station.control.joint.config import ConfigSection, HomeConfig, Limits, MotionLimits, RobotConfig
from pear.deploy.station.control.robots.piper.layout import LAYOUT


class CommissioningFields:
    """Check numeric settings when supplied and let discovery load an incomplete template."""

    def check_positive_scalar(self, name: str) -> None:
        value = getattr(self, name)
        if RobotConfig.placeholder_key(value, name):
            return
        if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be positive and finite")

    def check_vector(self, name: str, size: int, *, positive: bool = False) -> None:
        values = getattr(self, name)
        if isinstance(values, str) and RobotConfig.placeholder_key(values, name):
            return
        if not isinstance(values, list) or len(values) != size:
            raise ValueError(f"{name} must contain {size} numbers")
        if any(
            isinstance(value, bool)
            or not isinstance(value, Real)
            or not math.isfinite(value)
            or (positive and value <= 0)
            for value in values
        ):
            raise ValueError(f"{name} must contain {'positive ' if positive else ''}finite numbers")


@dataclass
class PiperMotionLimits(CommissioningFields, MotionLimits):
    velocity: Any = MISSING
    acceleration: Any = MISSING
    jerk: Any = MISSING

    def __post_init__(self) -> None:
        self.check_lengths(LAYOUT.coordinate_count)

    def check_lengths(self, coordinate_count: int) -> None:
        for name in ("velocity", "acceleration", "jerk"):
            self.check_vector(name, coordinate_count, positive=True)


@dataclass
class PiperLimits(PiperMotionLimits, Limits):
    tracking_error: Any = MISSING

    def __post_init__(self) -> None:
        super().__post_init__()
        if any(lower >= upper for lower, upper in zip(self.lower_bounds, self.upper_bounds, strict=True)):
            raise ValueError("Every lower limit must be below its upper limit")

    def check_lengths(self, coordinate_count: int) -> None:
        super().check_lengths(coordinate_count)
        self.check_vector("tracking_error", coordinate_count, positive=True)
        self.check_vector("lower_bounds", coordinate_count)
        self.check_vector("upper_bounds", coordinate_count)


@dataclass
class ArmConfig(ConfigSection):
    adapter_serial: str = MISSING
    limits: PiperLimits = MISSING


@dataclass
class CameraCrop(ConfigSection):
    """A window of a camera's RGB frame, in pixels, which the preview and the observations both show."""

    x_offset: int = MISSING  # of the window's left edge from the frame's
    y_offset: int = MISSING  # of the window's top edge from the frame's
    width: int = MISSING
    height: int = MISSING

    def __post_init__(self) -> None:
        super().__post_init__()

        self.check_range("x_offset", at_least=0)
        self.check_range("y_offset", at_least=0)
        self.check_range("width", above=0)
        self.check_range("height", above=0)
        frame_width, frame_height = CameraConfig.FRAME_WIDTH, CameraConfig.FRAME_HEIGHT
        if self.x_offset + self.width > frame_width or self.y_offset + self.height > frame_height:
            raise ValueError(f"Camera crop must fit within the {frame_width}x{frame_height} RGB frame")


@dataclass
class CameraConfig(ConfigSection):
    """One RealSense camera of the robot: its serial number, its role among the robot's cameras and its crop."""

    FRAME_WIDTH = 640  # pixels of every camera's RGB frame
    FRAME_HEIGHT = 480
    FRAME_RATE = 30  # frames a second of every camera's RGB stream
    ROLES = ("left", "top", "right")  # the roles of the robot's cameras

    serial: str = MISSING  # the camera's serial number in the RealSense SDK, not its USB serial
    role: str = MISSING  # one of ROLES
    crop: CameraCrop | None = None  # None: the whole frame

    def __post_init__(self) -> None:
        super().__post_init__()

        if self.role not in self.ROLES:
            raise ValueError(f"{type(self).__name__}.role must be one of {', '.join(self.ROLES)}")


@dataclass
class CartesianGeometry(ConfigSection):
    base_spacing_m: float = MISSING
    tool_offset_m: float = MISSING
    max_rotation_rad: float = MISSING
    position_residual_m: float = MISSING
    rotation_residual_rad: float = MISSING

    def __post_init__(self) -> None:
        super().__post_init__()
        self.check_range("base_spacing_m", above=0)
        self.check_range("tool_offset_m", at_least=0)
        self.check_range("max_rotation_rad", above=0, at_most=math.pi)
        self.check_range("position_residual_m", above=0)
        self.check_range("rotation_residual_rad", above=0)


@dataclass
class PiperHomeConfig(CommissioningFields, HomeConfig):
    left_pose: Any = MISSING
    right_pose: Any = MISSING
    joint_tolerance: Any = MISSING
    limits: PiperMotionLimits | None = None

    def __post_init__(self) -> None:
        super().__post_init__()
        for arm in LAYOUT.arms:
            self.check_vector(f"{arm}_pose", LAYOUT.coordinate_count)
        self.check_vector("joint_tolerance", LAYOUT.joint_count, positive=True)

    def arm_pose(self, arm: str) -> list[float]:
        return getattr(self, f"{arm}_pose")


@dataclass
class PiperConfig(CommissioningFields, RobotConfig):
    LAYOUT = LAYOUT

    position_tolerance: Any = MISSING
    gripper_tolerance: Any = MISSING
    feedback_position_tolerance: Any = MISSING
    velocity_tolerance: Any = MISSING
    gripper_force_n: Any = MISSING
    speed_percent: int = 20
    enable_align_max_rad: float = 0.17
    enable_align_speed_percent: int = 10
    disable_on_close: bool = False
    arms: dict[str, ArmConfig] = MISSING
    cameras: list[CameraConfig] = MISSING
    geometry: CartesianGeometry = MISSING
    home: PiperHomeConfig | None = None

    def __post_init__(self) -> None:
        if set(self.arms) != set(LAYOUT.arms):
            raise ValueError("Exactly left and right follower arms are required")
        if len({arm.adapter_serial for arm in self.arms.values()}) != len(LAYOUT.arms):
            raise ValueError("Follower USB-CAN serial numbers must be distinct")
        if len({camera.serial for camera in self.cameras}) != len(self.cameras):
            raise ValueError("Camera serials must be unique")
        if {camera.role for camera in self.cameras} != set(CameraConfig.ROLES) or len(self.cameras) != 3:
            raise ValueError("Exactly left, top and right cameras are required")

        super().__post_init__()
        self.check_positive_scalar("gripper_force_n")
        super().check_range("enable_align_max_rad", at_least=0)
        for name in ("speed_percent", "enable_align_speed_percent"):
            percent = getattr(self, name)
            if type(percent) is not int or not 1 <= percent <= 100:
                raise ValueError(f"PiPER {name} must be an integer in [1, 100]")
        if self.home is not None:
            for arm, limits in self.arm_limits().items():
                pose = self.home.arm_pose(arm)
                if isinstance(pose, list) and any(
                    not lower <= value <= upper
                    for value, lower, upper in zip(pose, limits.lower_bounds, limits.upper_bounds, strict=True)
                ):
                    raise ValueError(f"{arm}: Home must lie inside configured position bounds")

    def check_range(self, name: str, **bounds: Any) -> None:
        # The four tolerances use Any so OmegaConf can retain the template markers.
        if not self.placeholder_key(getattr(self, name), name):
            self.check_positive_scalar(name)
            super().check_range(name, **bounds)

    def arm_limits(self) -> dict[str, Limits]:
        return {arm: config.limits for arm, config in self.arms.items()}

    def motion_blockers(self) -> list[str]:
        placeholder = self.first_placeholder()
        return [f"{placeholder} is a placeholder in the PiPER station configuration"] if placeholder else []

    def feeds_velocity(self, arm: str) -> bool:
        return False
