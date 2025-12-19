import os
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R

os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"


class RobotKinematics:
    def __init__(
        self,
        xml_path: str,
        ee_frame_names: list[str],
        position_weight: float = 10.0,
        rotation_weight: float = 1.0,
    ):
        import casadi
        from pinocchio import casadi as cpin

        self.casadi = casadi
        self.cpin = cpin

        # Load MJCF → Pinocchio Model
        self.model = pin.buildModelFromMJCF(xml_path)
        self.data = self.model.createData()

        # Save specified end-effectors
        self.ee_frame_names = ee_frame_names
        self.ee_frame_ids = [self.model.getFrameId(name) for name in ee_frame_names]
        self.num_ee = len(self.ee_frame_ids)

        # Casadi model
        self.cmodel = cpin.Model(self.model)
        self.cdata = self.cmodel.createData()

        casadi_SX = casadi.SX
        self.cq = casadi_SX.sym("q", self.model.nq, 1)
        self.cTf = casadi_SX.sym("tf", 4 * self.num_ee, 4)

        cpin.framesForwardKinematics(self.cmodel, self.cdata, self.cq)

        pos_errs, rot_errs = [], []
        for i, fid in enumerate(self.ee_frame_ids):
            oMf = self.cdata.oMf[fid]
            tf_i = self.cTf[4 * i : 4 * (i + 1), :]
            pos_errs.append(oMf.translation - tf_i[:3, 3])
            rot_errs.append(cpin.log3(oMf.rotation @ tf_i[:3, :3].T))

        self.translational_error = casadi.Function(
            "trans", [self.cq, self.cTf], [casadi.vertcat(*pos_errs)]
        )
        self.rotational_error = casadi.Function(
            "rot", [self.cq, self.cTf], [casadi.vertcat(*rot_errs)]
        )

        self.opti = casadi.Opti()
        self.var_q = self.opti.variable(self.model.nq)
        self.var_q_last = self.opti.parameter(self.model.nq)
        self.param_tf = self.opti.parameter(4 * self.num_ee, 4)

        # Cost
        self.opti.minimize(
            position_weight * casadi.sumsqr(self.translational_error(self.var_q, self.param_tf))
            + rotation_weight * casadi.sumsqr(self.rotational_error(self.var_q, self.param_tf))
            + 0.0 * casadi.sumsqr(self.var_q - self.var_q_last)
        )

        # Joint limits
        self.opti.subject_to(
            self.opti.bounded(
                self.model.lowerPositionLimit, self.var_q, self.model.upperPositionLimit
            )
        )

        self.opti.solver("ipopt", {"ipopt": {"print_level": 0}, "print_time": False})
        self.init_data = np.zeros(self.model.nq)

    def fk(self, q: np.ndarray, index: int = 0):
        qq = np.zeros(self.model.nq)
        qq[: len(q)] = q

        pin.forwardKinematics(self.model, self.data, qq)
        pin.updateFramePlacements(self.model, self.data)

        omf = self.data.oMf[self.ee_frame_ids[index]]
        r = R.from_matrix(omf.rotation).as_euler("xyz")
        return np.hstack([omf.translation, r])

    def ik(self, ref_q: np.ndarray, targets: np.ndarray):
        self.init_data = ref_q

        tf = np.zeros((4 * self.num_ee, 4))
        for i in range(self.num_ee):
            xyz = targets[i, :3]
            euler = targets[i, 3:]
            T = np.eye(4)
            T[:3, :3] = R.from_euler("xyz", euler).as_matrix()
            T[:3, 3] = xyz
            tf[4 * i : 4 * (i + 1), :] = T

        self.opti.set_initial(self.var_q, self.init_data)
        self.opti.set_value(self.param_tf, tf)
        self.opti.set_value(self.var_q_last, self.init_data)

        try:
            self.opti.solve_limited()
            sol = np.array(self.opti.value(self.var_q)).flatten()
            self.init_data = sol
            return True, sol
        except:
            return False, ref_q
