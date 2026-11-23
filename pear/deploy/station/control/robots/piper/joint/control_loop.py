from pear.deploy.station.control.joint.control_loop import Braking, JointControlLoop
from pear.deploy.station.control.joint.recovery import MeasuredHoldRecovery
from pear.deploy.station.control.robots.piper.joint.grippers import PiperGripperOperation


class PiperControlLoop(JointControlLoop):
    """Track the two streamed joint targets and judge gripper endpoints from width."""

    GRIPPER_OPERATION_CLASS = PiperGripperOperation
    RECOVERY_POLICY_CLASS = MeasuredHoldRecovery
    BRAKING = Braking.MOVE_CAPS
    CHECKS_VELOCITY_RMS = True
