from roboticstoolbox.robot.ETS import ETS
from roboticstoolbox.robot import Robot

from .base import KinematicsBase, get_urdf_path


class Elfin3(Robot):
    def __init__(self):
        tld, urdf_relative_path = get_urdf_path("elfin3")
        links, name, urdf_string, urdf_filepath = self.URDF_read(urdf_relative_path, tld=str(tld))

        super().__init__(
            links,
            name=name.upper(),
            manufacturer="Hans Robot",
            gripper_links=links[-1],
            urdf_string=urdf_string,
            urdf_filepath=urdf_filepath,
        )

        self.qlim = [
            [-3.14, -2.35, -2.6, -3.14, -2.56, -3.14],
            [3.14, 2.35, 2.6, 3.14, 2.56, 3.14],
        ]


class Elfin3Kinematics(KinematicsBase):
    def _create_from_ETS(self) -> ETS:
        return Elfin3()
