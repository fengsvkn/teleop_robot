from .base import InputController


class KeyboardController(InputController):
    """Generate motion deltas from keyboard input."""

    def __init__(
        self,
        step_sizes: dict[str, float] = {
            "x": 0.001,
            "y": 0.001,
            "z": 0.001,
            "rx": 0.001,
            "ry": 0.001,
            "rz": 0.001,
        },
    ):
        super().__init__(step_sizes)
        self.key_states = {
            "forward_x": False,
            "backward_x": False,
            "forward_y": False,
            "backward_y": False,
            "forward_z": False,
            "backward_z": False,
            "roll_left": False,
            "roll_right": False,
            "pitch_up": False,
            "pitch_down": False,
            "yaw_left": False,
            "yaw_right": False,
            "return_home": False,
        }
        self.listener = None

    def start(self):
        """Start the keyboard listener."""
        from pynput import keyboard

        def on_press(key):
            try:
                if key == keyboard.Key.up:
                    self.key_states["forward_x"] = True
                elif key == keyboard.Key.down:
                    self.key_states["backward_x"] = True
                elif key == keyboard.Key.left:
                    self.key_states["forward_y"] = True
                elif key == keyboard.Key.right:
                    self.key_states["backward_y"] = True
                elif key == keyboard.Key.shift:
                    self.key_states["backward_z"] = True
                elif key == keyboard.Key.shift_r:
                    self.key_states["forward_z"] = True
                elif key == keyboard.KeyCode.from_char("q"):
                    self.key_states["roll_left"] = True
                elif key == keyboard.KeyCode.from_char("e"):
                    self.key_states["roll_right"] = True
                elif key == keyboard.KeyCode.from_char("a"):
                    self.key_states["pitch_up"] = True
                elif key == keyboard.KeyCode.from_char("d"):
                    self.key_states["pitch_down"] = True
                elif key == keyboard.KeyCode.from_char("z"):
                    self.key_states["yaw_left"] = True
                elif key == keyboard.KeyCode.from_char("c"):
                    self.key_states["yaw_right"] = True
                elif key == keyboard.Key.space:
                    self.key_states["return_home"] = True
            except AttributeError:
                pass

        def on_release(key):
            try:
                if key == keyboard.Key.up:
                    self.key_states["forward_x"] = False
                elif key == keyboard.Key.down:
                    self.key_states["backward_x"] = False
                elif key == keyboard.Key.left:
                    self.key_states["forward_y"] = False
                elif key == keyboard.Key.right:
                    self.key_states["backward_y"] = False
                elif key == keyboard.Key.shift:
                    self.key_states["backward_z"] = False
                elif key == keyboard.Key.shift_r:
                    self.key_states["forward_z"] = False
                elif key == keyboard.KeyCode.from_char("q"):
                    self.key_states["roll_left"] = False
                elif key == keyboard.KeyCode.from_char("e"):
                    self.key_states["roll_right"] = False
                elif key == keyboard.KeyCode.from_char("a"):
                    self.key_states["pitch_up"] = False
                elif key == keyboard.KeyCode.from_char("d"):
                    self.key_states["pitch_down"] = False
                elif key == keyboard.KeyCode.from_char("z"):
                    self.key_states["yaw_left"] = False
                elif key == keyboard.KeyCode.from_char("c"):
                    self.key_states["yaw_right"] = False
                elif key == keyboard.Key.space:
                    self.key_states["return_home"] = False
            except AttributeError:
                pass

        self.listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        self.listener.start()

        print("键盘控制:")
        print("  方向键:  X-Y平面移动")
        print("  Shift and Shift_R: Z轴移动")
        print("  Q/E: 左右摇头")
        print("  A/D: 上下点头")
        print("  Z/C: 左右偏转")

    def stop(self):
        """Stop the keyboard listener."""
        if self.listener and self.listener.is_alive():
            self.listener.stop()

    def get_transition_deltas(self):
        """Get the current movement deltas from keyboard state."""
        delta_x = delta_y = delta_z = 0.0

        if self.key_states["forward_x"]:
            delta_x += self.x_step_size
        if self.key_states["backward_x"]:
            delta_x -= self.x_step_size
        if self.key_states["forward_y"]:
            delta_y += self.y_step_size
        if self.key_states["backward_y"]:
            delta_y -= self.y_step_size
        if self.key_states["forward_z"]:
            delta_z += self.z_step_size
        if self.key_states["backward_z"]:
            delta_z -= self.z_step_size

        return delta_x, delta_y, delta_z

    def get_rotation_deltas(self):
        delta_rx = delta_ry = delta_rz = 0.0

        if self.key_states["roll_left"]:
            delta_rx += self.x_step_size
        if self.key_states["roll_right"]:
            delta_rx -= self.x_step_size
        if self.key_states["pitch_up"]:
            delta_ry += self.y_step_size
        if self.key_states["pitch_down"]:
            delta_ry -= self.y_step_size
        if self.key_states["yaw_left"]:
            delta_rz += self.z_step_size
        if self.key_states["yaw_right"]:
            delta_rz -= self.z_step_size

        return delta_rx, delta_ry, delta_rz
