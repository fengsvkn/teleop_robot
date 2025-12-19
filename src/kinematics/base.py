import logging
import os
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R


os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"


class RobotKinematics(object):
    """机器人运动学。"""

    def __init__(
        self,
        urdf_path: str,
        target_frame_name: str = "joint_7",
        joint_names: list[str] | None = None,
        position_weight: float = 10.0,
        rotatoin_weight: float = 1.0,
    ):
        try:
            import casadi
            import pinocchio as pin  # type: ignore[import-not-found]
            from pinocchio import casadi as cpin

        except ImportError as e:
            raise ImportError("pinocchio is required for RobotKinematics.") from e

        self.target_frame_name = target_frame_name

        self.model = pin.buildModelFromMJCF(urdf_path)
        self.data = self.model.createData()

        # Set joint names
        self.joint_names = list(self.model.names)[-self.model.njoints :] if joint_names is None else joint_names

        # Creating Casadi models and data for symbolic computing
        self.cmodel = cpin.Model(self.model)
        self.cdata = self.cmodel.createData()

        # Creating symbolic variables
        self.cq = casadi.SX.sym("q", self.model.nq, 1)
        self.cTf = casadi.SX.sym("tf", 4, 4)
        cpin.framesForwardKinematics(self.cmodel, self.cdata, self.cq)

        # Get the end effector ID and define the error function
        self.ee_frame_id = self.model.getFrameId(self.target_frame_name)

        self.translational_error = casadi.Function(
            "translational_error",
            [self.cq, self.cTf],
            [casadi.vertcat(self.cdata.oMf[self.ee_frame_id].translation - self.cTf[:3, 3])],
        )
        self.rotational_error = casadi.Function(
            "rotational_error",
            [self.cq, self.cTf],
            [casadi.vertcat(cpin.log3(self.cdata.oMf[self.ee_frame_id].rotation @ self.cTf[:3, :3].T))],
        )

        # Defining the optimization problem
        self.opti = casadi.Opti()
        self.var_q = self.opti.variable(self.model.nq)
        self.var_q_last = self.opti.parameter(self.model.nq)  # for smooth
        self.param_tf = self.opti.parameter(4, 4)
        self.translational_cost = casadi.sumsqr(self.translational_error(self.var_q, self.param_tf))
        self.rotation_cost = casadi.sumsqr(self.rotational_error(self.var_q, self.param_tf))
        self.regularization_cost = casadi.sumsqr(self.var_q)
        self.smooth_cost = casadi.sumsqr(self.var_q - self.var_q_last)

        # Setting optimization constraints and goals
        self.opti.subject_to(
            self.opti.bounded(self.model.lowerPositionLimit, self.var_q, self.model.upperPositionLimit)
        )

        self.opti.minimize(
            position_weight * self.translational_cost
            + rotatoin_weight * self.rotation_cost
            + 0.0 * self.regularization_cost
            + 0.1 * self.smooth_cost
        )

        ##### IPOPT #####
        opts = {
            "ipopt": {
                "print_level": 0,
                "max_iter": 500,
                "tol": 1e-4,
                # 'hessian_approximation':"limited-memory"
            },
            "print_time": False,  # print or not
            "calc_lam_p": False,  # https://github.com/casadi/casadi/wiki/FAQ:-Why-am-I-getting-%22NaN-detected%22in-my-optimization%3F
        }
        self.opti.solver("ipopt", opts)

        self.init_data = np.zeros(self.model.nq)

    def fk(self, joint_pos_rad: np.ndarray) -> np.ndarray:
        """正运动学求解。

        Parameters
        ----------
        target_joints_rad : np.ndarray
            目标关节角。单位：弧度。

        Returns
        -------
        Tuple[bool, np.ndarray]
            是否成功，末端位姿数组[X, Y, Z, roll, pitch, yaw]。
        """

        nq = self.model.nq
        q = np.zeros(nq)
        q[: min(len(joint_pos_rad), nq)] = joint_pos_rad[: min(len(joint_pos_rad), nq)]

        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        omf = self.data.oMf[self.ee_frame_id]  # SE3

        euler = R.from_matrix(omf.rotation).as_euler("xyz", degrees=False)

        mat = np.eye(4)
        mat[:3, :3] = omf.rotation
        mat[:3, 3] = omf.translation

        x, y, z = omf.translation

        return True, np.array([x, y, z, *euler])

    def ik(self, ref_joints_rad: np.ndarray, target_cartesian: np.ndarray) -> tuple[bool, np.ndarray]:
        """逆运动学求解。

        Parameters
        ----------
        ref_joints_rad : np.ndarray
            参考关节角，单位：弧度。
        target_cartesian : np.ndarray
            目标笛卡尔坐标，格式：[X, Y, Z, roll, pitch, yaw]，单位：弧度。

        Returns
        -------
        Tuple[bool, np.ndarray]
            是否成功，目标关节角数组，单位：弧度。
        """

        if ref_joints_rad is not None:
            self.init_data = ref_joints_rad

        target_transition = target_cartesian[:3]
        target_euler = target_cartesian[3:]
        mat = R.from_euler("xyz", target_euler, degrees=False).as_matrix()
        tf = np.eye(4)
        tf[:3, :3] = mat
        tf[:3, 3] = target_transition

        self.opti.set_initial(self.var_q, self.init_data)
        self.opti.set_value(self.param_tf, tf)
        self.opti.set_value(self.var_q_last, self.init_data)  # for smooth

        try:
            self.opti.solve_limited()
            sol_q = self.opti.value(self.var_q)

            self.init_data = sol_q

            joint_pos_rad = np.zeros(self.model.nq)
            joint_pos_rad[: len(sol_q)] = sol_q

            return True, joint_pos_rad

        except Exception as e:
            logging.exception("IK solver failed: %s", e)
            return False, ref_joints_rad
