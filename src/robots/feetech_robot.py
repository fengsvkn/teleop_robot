import platform
import draccus
import numpy as np
from pathlib import Path
from typing import Tuple

from .motors import MotorCalibration
from .motors.feetech.feetech import FeetechMotorsBus
from .base import RobotBase, RobotKinematics


class FeetechRobot(RobotBase):
    def __init__(self, port: str, calibration_path: str, kinematics_solver: RobotKinematics):
        super().__init__(kinematics_solver)

        self.port = self.get_port(port)
        self.calibration_path = Path(calibration_path).resolve()
        self.calibration = None
        if self.calibration_path.is_file():
            self._load_calibration()

        self.bus = FeetechMotorsBus(
            port=self.port,
            motors=self.motors,
            calibration=self.calibration,
        )

    @property
    def motors(self):
        pass

    def get_port(self, port: str):
        if platform.system() == "Windows":
            from ..utils import USBDeviceManager

            mgr = USBDeviceManager().load()
            if not mgr.devices:
                return port

            return mgr.devices[port]["Drive Letter"]

        return port

    def _load_calibration(self, fpath: Path | None = None) -> None:
        fpath = self.calibration_path if fpath is None else fpath
        with open(fpath) as f, draccus.config_type("json"):
            self.calibration = draccus.load(dict[str, MotorCalibration], f)

    def connect(self) -> bool:
        try:
            self.bus.connect()
        except Exception as e:
            print("连接机械臂异常：", e)
            return False

        return True

    def write_joints(self, joints_rad: np.ndarray) -> bool:
        joint_angles = np.rad2deg(joints_rad)
        joint_values = {}
        for name, motor in self.bus.motors.items():
            joint_values[name] = joint_angles[motor.id - 1]
        try:
            self.bus.sync_write("Goal_Position", joint_values)
            return True
        except Exception as e:
            print("写入角度数据失败：", e)
            return False

    def read_joints(self) -> Tuple[bool, np.ndarray]:
        try:
            joints = self.bus.read("Present_Position")
            return True, joints
        except Exception as e:
            print(f"读取机械臂关节角失败：{e}")
            return False, np.empty(0)

    def disconnect(self):
        self.bus.disconnect()

    def fk(self, target_joints: np.ndarray) -> Tuple[bool, np.ndarray]:
        return self.solver.fk(target_joints)

    def ik(self, ref_joints_rad: np.ndarray, target_cartesian: np.ndarray) -> Tuple[bool, np.ndarray]:
        return self.solver.ik(ref_joints_rad, target_cartesian)
