from .base import KinematicsBase


# class S01OO(Robot):
#     def __init__(self):
#         links, name, urdf_string, urdf_filepath = self.URDF_read(
#             "models/so100/so100.urdf", tld=r"C:\Users\chlai\projects\teleop_robot"
#         )
#         for link in links:
#             print(link)
#         super().__init__(
#             links[:-1],
#             name=name.upper(),
#             manufacturer="SO100",
#             gripper_links=None,
#             urdf_string=urdf_string,
#             urdf_filepath=urdf_filepath,
#         )

#         self.qlim = [[-2.1, -3.14158, -0.2, -1.5, -3.14158], [2.1, 0.2, 3.14158, 1.5, 3.14158]]


class SO100Kinematics(KinematicsBase):
    def _create_from_ETS(self):
        from roboticstoolbox.robot.ET import ET

        # to joint 1
        # E1 = ET.tx(0.0612)
        # E2 = ET.tz(0.0598)
        # E3 = ET.Rz()

        # to joint 2
        E4 = ET.tx(0.02943)
        E5 = ET.tz(0.05504)
        E6 = ET.Ry()

        # to joint 3
        E7 = ET.tx(0.1127)
        E8 = ET.tz(-0.02798)
        E9 = ET.Ry()

        # to joint 4
        E10 = ET.tx(0.13504)
        E11 = ET.tz(0.00519)
        E12 = ET.Ry()

        # to joint 5
        E13 = ET.tx(0.0593)
        E14 = ET.tz(0.00996)
        E15 = ET.Rx()

        # E17 = ET.tx(0.09538)
        # to gripper

        robot = E4 * E5 * E6 * E7 * E8 * E9 * E10 * E11 * E12 * E13 * E14 * E15

        # Set joint limits
        robot.qlim = [[-3.14158, -0.2, -1.5, -3.14158], [0.2, 3.14158, 1.5, 3.14158]]

        return robot

    def _create_model(self):
        import pinocchio as pin

        model = pin.buildModelFromUrdf("models/so100/so100.urdf")
        data = model.createData()
        # frame id
        frame_id = model.getFrameId("gripper")

        # 选取子集关节（按 configuration 向量 q 的索引）
        self.active_idx = [1, 2, 3, 4]
        self.n_active = len(self.active_idx)

        return model, data, frame_id
