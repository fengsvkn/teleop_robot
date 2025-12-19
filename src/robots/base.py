import numpy as np
from abc import abstractmethod
from typing import Tuple

from ..kinematics import RobotKinematics


class RobotBase(object):
    def __init__(self, kinematics_solver: RobotKinematics | None = None):
        self.solver = kinematics_solver

    def connect(self) -> bool:
        pass

    @abstractmethod
    def disconnect(self) -> bool:
        pass

    @abstractmethod
    def write_joints(self) -> bool:
        pass

    @abstractmethod
    def read_joints(self) -> Tuple[bool, np.ndarray]:
        pass

    @abstractmethod
    def fk(self, target_joints: np.ndarray) -> Tuple[bool, np.ndarray]:
        pass

    @abstractmethod
    def ik(self, ref_joints_rad: np.ndarray, target_cartesian: np.ndarray) -> Tuple[bool, np.ndarray]:
        pass

    # def _validate_joint_motion(self, ref_joints_rad: np.ndarray, target_joints_rad: np.ndarray) -> bool:
    #     """对于单次移动，限制每个角度的变化的最大值，如果超过最大值，则认为逆解无效。默认角度为弧度。"""
    #     ref_joints = np.asarray(ref_joints_rad)
    #     target_joints = np.asarray(target_joints_rad)
    #     deltas = np.abs(target_joints - ref_joints)
    #     return bool((deltas < self.max_joint_delta_ik).all())
