from .motors import Motor, MotorNormMode
from .feetech_robot import FeetechRobot


class SAM01Robot(FeetechRobot):
    motors = {
        "shoulder_pan": Motor(1, "sts3215", MotorNormMode.DEGREES),
        "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
        "elbow_flex": Motor(3, "sts3215", MotorNormMode.DEGREES),
        "wrist_flex": Motor(4, "sts3215", MotorNormMode.DEGREES),
        "forearm_roll": Motor(5, "sts3215", MotorNormMode.DEGREES),
        "wrist_roll": Motor(6, "sts3215", MotorNormMode.DEGREES),
        "gripper": Motor(7, "sts3215", MotorNormMode.DEGREES),
    }
