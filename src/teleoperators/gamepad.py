import logging
from .base import InputController


class GamepadController(InputController):
    """Generate motion deltas from gamepad input."""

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
        deadzone=0.1,
    ):
        super().__init__(step_sizes)
        self.deadzone = deadzone
        self.joystick = None
        self.key_states = {
            "roll_left": False,
            "roll_right": False,
            "pitch_up": False,
            "pitch_down": False,
            "yaw_left": False,
            "yaw_right": False,
            "gripper_open": False,
            "gripper_close": False,
        }

    def start(self):
        """Initialize pygame and the gamepad."""
        import pygame

        pygame.init()
        pygame.joystick.init()

        if pygame.joystick.get_count() == 0:
            logging.error("No gamepad detected. Please connect a gamepad and try again.")
            self.running = False
            return

        self.joystick = pygame.joystick.Joystick(0)
        self.joystick.init()
        logging.info(f"Initialized gamepad: {self.joystick.get_name()}")

        print("手柄控制:")
        print("  左遥感: X-Y平面移动")
        print("  右遥感 (垂直): Z轴移动")
        print("  上下方向键: 点头抬头")
        print("  左右方向键：左右摆头")
        print("  LB/RB: 左右旋转")

    def stop(self):
        """Clean up pygame resources."""
        import pygame

        if pygame.joystick.get_init():
            if self.joystick:
                self.joystick.quit()
            pygame.joystick.quit()
        pygame.quit()

    def update(self):
        """Process pygame events to get fresh gamepad readings."""
        import pygame

        for event in pygame.event.get():
            if event.type == pygame.JOYHATMOTION:
                hat_value = event.value
                # hat_value 值分布如下:
                # (0, 0) for center
                # (0, 1) for up
                # (0, -1) for down
                # (1, 0) for right
                # (-1, 0) for left
                # (1, 1) for up-right, etc.
                if hat_value[0] == 0:
                    self.key_states["yaw_left"] = False
                    self.key_states["yaw_right"] = False
                elif hat_value[0] == 1:
                    self.key_states["yaw_left"] = False
                    self.key_states["yaw_right"] = True
                else:
                    self.key_states["yaw_left"] = True
                    self.key_states["yaw_right"] = False

                if hat_value[1] == 0:
                    self.key_states["pitch_up"] = False
                    self.key_states["pitch_down"] = False
                elif hat_value[1] == 1:
                    self.key_states["pitch_up"] = True
                    self.key_states["pitch_down"] = False
                else:
                    self.key_states["pitch_up"] = False
                    self.key_states["pitch_down"] = True
            elif event.type == pygame.JOYBUTTONDOWN:
                # LB
                if event.button == 4:
                    self.key_states["roll_left"] = True
                # RB
                elif event.button == 5:
                    self.key_states["roll_right"] = True
                # LT
                elif event.button == 6:
                    self.key_states["gripper_open"] = True
                # RT
                elif event.button == 7:
                    self.key_states["gripper_close"] = True
            elif event.type == pygame.JOYBUTTONUP:
                if event.button == 4:
                    self.key_states["roll_left"] = False
                elif event.button == 5:
                    self.key_states["roll_right"] = False
                elif event.button == 6:
                    self.key_states["gripper_open"] = False
                elif event.button == 7:
                    self.key_states["gripper_close"] = False

    def get_transition_deltas(self):
        """Get the current movement deltas from gamepad state."""
        import pygame

        try:
            # Read joystick axes
            # Left stick X and Y (typically axes 0 and 1)
            x_input = self.joystick.get_axis(0)  # Up/Down (often inverted)
            y_input = self.joystick.get_axis(1)  # Left/Right

            # Right stick Y (typically axis 3 or 4)
            z_input = self.joystick.get_axis(3)  # Up/Down for Z

            # Apply deadzone to avoid drift
            x_input = 0 if abs(x_input) < self.deadzone else x_input
            y_input = 0 if abs(y_input) < self.deadzone else y_input
            z_input = 0 if abs(z_input) < self.deadzone else z_input

            # Calculate deltas (note: may need to invert axes depending on controller)
            delta_x = -x_input * self.x_step_size  # Forward/backward
            delta_y = y_input * self.y_step_size  # Left/right
            delta_z = -z_input * self.z_step_size  # Up/down

            return delta_x, delta_y, delta_z

        except pygame.error:
            logging.error("Error reading gamepad. Is it still connected?")
            return 0.0, 0.0, 0.0

    def get_rotation_deltas(self):
        delta_rx = delta_ry = delta_rz = 0.0

        if self.key_states["roll_left"]:
            delta_ry += self.ry_step_size
        if self.key_states["roll_right"]:
            delta_ry -= self.ry_step_size
        if self.key_states["pitch_up"]:
            delta_rx += self.rx_step_size
        if self.key_states["pitch_down"]:
            delta_rx -= self.rx_step_size
        if self.key_states["yaw_left"]:
            delta_rz += self.rz_step_size
        if self.key_states["yaw_right"]:
            delta_rz -= self.rz_step_size

        return delta_rx, delta_ry, delta_rz

    def get_gripper_delta(self):
        gripper_delta = 0.0

        if self.key_states["gripper_close"]:
            gripper_delta = -self.gripper_step_size
        if self.key_states["gripper_open"]:
            gripper_delta = self.gripper_step_size

        return gripper_delta
