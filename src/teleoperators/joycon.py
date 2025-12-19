import logging
import time
import numpy as np
from pyjoycon import JoyCon, get_L_id
from .base import InputController


class JoyConController(InputController):
    def __init__(
        self,
        step_sizes: dict[str, float] = {
            "x": 0.01,
            "y": 0.01,
            "z": 0.01,
            "rx": 0.01,
            "ry": 0.01,
            "rz": 0.01,
            "gripper": 0.1,
        },
        deadzone=600,
        gyro_gain=0.98,
        acc_gain=0.02,
        gyro_sensitivity=0.0003,
    ):
        super().__init__(step_sizes)
        joycon_id = get_L_id()
        self.joycon = JoyCon(*joycon_id)
        self.deadzone = deadzone
        self.gyro_gain = gyro_gain
        self.acc_gain = acc_gain
        self.gyro_sensitivity = gyro_sensitivity

        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self.last_time = time.time()

        status = self.joycon.get_status()
        stick = status["analog-sticks"]["left"]
        self.zero_x = stick["horizontal"]
        self.zero_y = stick["vertical"]

        self.key_states = {
            "z_up": False,
            "z_down": False,
            "gripper_open": False,
            "gripper_close": False,
        }
        self.calibrate_center()

    def calibrate_center(self, num_samples: int = 50):
        """
        读取若干帧摇杆数据，求平均作为静止状态的零点
        调用时请确保摇杆在中间不动
        """
        print("请保持摇杆不动，正在校准零点...")
        xs, ys = [], []
        for _ in range(num_samples):
            status = self.joycon.get_status()
            stick = status["analog-sticks"]["left"]
            xs.append(stick["horizontal"])
            ys.append(stick["vertical"])
            time.sleep(0.01)

        self.zero_x = int(np.mean(xs))
        self.zero_y = int(np.mean(ys))
        print(f"校准完成：zero_x={self.zero_x}, zero_y={self.zero_y}")

    def start(self):
        print("Joy-Con teleoperation ready")

    def stop(self):
        pass

    def update(self):
        status = self.joycon.get_status()
        btn = status["buttons"]["left"]

        self.key_states["gripper_close"] = btn["l"] == 1
        self.key_states["gripper_open"] = btn["zl"] == 1

        self.key_states["z_up"] = btn["up"] == 1
        self.key_states["z_down"] = btn["down"] == 1

    def get_transition_deltas(self):
        status = self.joycon.get_status()
        stick = status["analog-sticks"]["left"]

        x_raw = stick["horizontal"] - self.zero_x
        y_raw = stick["vertical"] - self.zero_y

        x_raw = 0 if abs(x_raw) < self.deadzone else x_raw
        y_raw = 0 if abs(y_raw) < self.deadzone else y_raw

        x_input = x_raw / 4095.0
        y_input = y_raw / 4095.0

        delta_x = -x_input * self.x_step_size
        delta_y = y_input * self.y_step_size

        if self.key_states["z_up"]:
            delta_z = +self.z_step_size
        elif self.key_states["z_down"]:
            delta_z = -self.z_step_size
        else:
            delta_z = 0

        return -delta_x, delta_y, delta_z

    def get_rotation_deltas(self):
        status = self.joycon.get_status()
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        gx = status["gyro"]["x"] * np.pi / 180
        gy = status["gyro"]["y"] * np.pi / 180
        gz = status["gyro"]["z"] * np.pi / 180

        self.pitch += gy * dt
        self.roll += gx * dt
        self.yaw += gz * dt

        ax = status["accel"]["x"]
        ay = status["accel"]["y"]
        az = status["accel"]["z"]

        acc_pitch = np.arctan2(-ax, np.sqrt(ay * ay + az * az))
        acc_roll = np.arctan2(ay, az)

        self.pitch = self.gyro_gain * self.pitch + self.acc_gain * acc_pitch
        self.roll = self.gyro_gain * self.roll + self.acc_gain * acc_roll

        return (
            self.pitch * self.gyro_sensitivity,
            self.roll * self.gyro_sensitivity,
            self.yaw * self.gyro_sensitivity,
        )

    def get_gripper_delta(self):
        if self.key_states["gripper_close"]:
            return -self.gripper_step_size
        if self.key_states["gripper_open"]:
            return self.gripper_step_size
        return 0.0




def main():
    print("=== Joy-Con Teleop Test ===")

    controller = JoyConController()
    controller.start()

    print("\n开始测试 Joy-Con 输入...")
    print("按 Ctrl+C 退出")
    print("--------------------------------------")

    try:
        while True:
            # 更新按钮状态
            controller.update()

            # 获取 XYZ 平移增量
            dx, dy, dz = controller.get_transition_deltas()

            # 获取姿态（rx/ry/rz）
            rx, ry, rz = controller.get_rotation_deltas()

            # 获取夹爪动作
            g = controller.get_gripper_delta()

            print(
                f"XYZ: ({dx:+.4f}, {dy:+.4f}, {dz:+.4f})  "
                f"Rot: ({rx:+.4f}, {ry:+.4f}, {rz:+.4f})  "
                f"Gripper: {g:+.3f}",
                end="\r"
            )

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\n退出测试")
        controller.stop()

if __name__ == "__main__":
    main()
