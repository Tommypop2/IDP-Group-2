"""Check the selected rack side and operate the jaw. Main owns the route."""

import config


class Gripper:
    def __init__(self, motor, sensors):
        self.motor = motor
        self.sensors = sensors
        self.state = "IDLE"
        self.cargo_pole = None

    def check_cargo(self, scan_side):
        """Return True for cargo, False for an empty slot, or None for no reading."""
        if scan_side == "LEFT":
            read_distance = self.sensors.read_left_distance
        if scan_side == "RIGHT":
            read_distance = self.sensors.read_right_distance

        try:
            distance_mm = read_distance()
        except (OSError, RuntimeError):
            # I2C errors and the VL53L0X driver's timeout give no usable range.
            return None
        if distance_mm is None or not 0 < distance_mm < 8190:
            return None
        return config.JUNCTION_OBJECT_MIN_MM <= distance_mm <= config.JUNCTION_OBJECT_MAX_MM

    def begin_pickup(self):
        """Read Hall once at the stopped pickup position, before closing."""
        self.cargo_pole = None
        pole = self.sensors.read_pole()
        if pole == "DISTRACTOR":
            self.state = "DISTRACTOR"
            return self.state
        if pole not in ("NORTH", "SOUTH"):
            raise ValueError("Unexpected Hall result: " + str(pole))

        self.motor.close_jaw()
        self.cargo_pole = pole
        self.state = "GRIPPING"
        return self.state

    def begin_open(self):
        """Start opening; update() finishes the command while the main loop runs."""
        self.motor.open_jaw()
        self.cargo_pole = None
        self.state = "RELEASING"
        return self.state

    def begin_drop(self):
        """Release cargo with the same opening movement used at startup."""
        return self.begin_open()

    def update(self):
        """Return (state, pole). Only a completed pickup carries a pole."""
        if not self.motor.update_jaw():
            return self.state, None
        if self.state == "GRIPPING" and self.motor.jaw_angle == config.JAW_CLOSE_ANGLE:
            self.state = "COMPLETE"

        elif self.state == "RELEASING" and self.motor.jaw_angle == config.JAW_OPEN_ANGLE:
            self.state = "COMPLETE"

        if self.state == "COMPLETE":
            return self.state, self.cargo_pole
        return self.state, None
