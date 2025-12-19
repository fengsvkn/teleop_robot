from roboticstoolbox.robot import Robot
from roboticstoolbox.robot.ETS import ETS

from .base import KinematicsBase, get_urdf_path


class SAM01(Robot):
    def __init__(self):
        tld, urdf_relative_path = get_urdf_path("sam_arm_left")
        links, name, urdf_string, urdf_filepath = self.URDF_read(urdf_relative_path, tld=str(tld))

        super().__init__(
            links[:-1],
            name=name.upper(),
            manufacturer="SAM01",
            urdf_string=urdf_string,
            urdf_filepath=urdf_filepath,
        )

        self.qlim = [
            [-3.14, -3.14, -3.14, -3.14, -3.14, -3.14],
            [3.14, 3.14, 3.14, 3.14, 3.14, 3.14],
        ]


class SAM01Kinematics(KinematicsBase):
    def _create_from_ETS(self) -> ETS:
        return SAM01()
