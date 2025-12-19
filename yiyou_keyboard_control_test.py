import numpy as np

from src.teleoperators.keyboard import KeyboardController
from src.simulation.mujoco_viewer import MujocoViewer
from src.kinematics.kinematics import RobotKinematics

keyboard = KeyboardController()

viewer = MujocoViewer(
    scene_path="./models/arm_yiyou/urdf/scene.xml",
    distance=1.5,
    azimuth=135,
    elevation=-30
)

solver = RobotKinematics(
    "./models/arm_yiyou/urdf/arm_yiyou.xml",
    ee_frame_names=["R6_JOINT", "L6_JOINT"],
)

q = np.array([
    -1.47, -0.36, 0, 0.95, 0.04, 0.41,
    -1.45, 0.77, 0.04, -1.38, -0.04, -0.11
])

LEFT = 1
target = solver.fk(q, LEFT)
home = target

keyboard.start()
viewer.update(q)
viewer.start()

while True:
    dx, dy, dz = keyboard.get_transition_deltas()
    rx, ry, rz = keyboard.get_rotation_deltas()
    delta = np.array([dx, dy, dz, rx, ry, rz])

    if keyboard.key_states["return_home"]:
        alpha = 0.02
        target = target + alpha * (home - target)
    else:
        target = target + delta

    targets = np.zeros((2, 6))
    targets[0] = solver.fk(q, 0)
    targets[1] = target

    success, q_new = solver.ik(q, targets)
    if success:
        q = q_new

    viewer.update(q)
