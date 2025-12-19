class InputController(object):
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
    ):
        self.x_step_size = step_sizes.get("x", 0.01)
        self.y_step_size = step_sizes.get("y", 0.01)
        self.z_step_size = step_sizes.get("z", 0.01)
        self.rx_step_size = step_sizes.get("rx", 0.01)
        self.ry_step_size = step_sizes.get("ry", 0.01)
        self.rz_step_size = step_sizes.get("rz", 0.01)
        self.gripper_step_size = step_sizes.get("gripper", 0.01)

        self.running = True

    def start(self):
        """Start the controller and initialize resources."""
        pass

    def stop(self):
        """Stop the controller and release resources."""
        pass

    def get_translation_deltas(self):
        """Get the current movement deltas (dx, dy, dz) in meters."""
        return 0.0, 0.0, 0.0

    def get_rotation_deltas(self):
        return 0.0, 0.0, 0.0

    def get_gripper_delta(self):
        return 0.0

    def update(self):
        """Update controller state - call this once per frame."""
        pass

    def __enter__(self):
        """Support for use in 'with' statements."""
        self.start()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Ensure resources are released when exiting 'with' block."""
        self.stop()
