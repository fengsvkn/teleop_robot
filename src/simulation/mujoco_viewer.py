import time
import numpy as np
import mujoco
import mujoco.viewer

from threading import Event, Thread


class MujocoViewer(Thread):
    def __init__(self, scene_path: str, distance: float = 3, azimuth: float = 0, elevation: float = -30):
        super().__init__()

        self.model = mujoco.MjModel.from_xml_path(scene_path)
        self.data = mujoco.MjData(self.model)

        self.handle = mujoco.viewer.launch_passive(self.model, self.data)
        self.handle.cam.distance = distance
        self.handle.cam.azimuth = azimuth
        self.handle.cam.elevation = elevation

        self.stop_event = Event()

    def update(self, qpos: np.ndarray):
        self.data.qpos[: len(qpos)] = qpos

    def get_qpos(self):
        return self.data.qpos

    def stop(self):
        self.stop_event.set()

    def run(self):
        step_start = time.time()
        while not self.stop_event.is_set() and self.handle.is_running():
            mujoco.mj_forward(self.model, self.data)

            with self.handle.lock():
                self.handle.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = int(self.data.time % 2)  # type: ignore

            mujoco.mj_step(self.model, self.data)
            self.handle.sync()

            time_until_next_step = self.model.opt.timestep - (time.time() - step_start)
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)
