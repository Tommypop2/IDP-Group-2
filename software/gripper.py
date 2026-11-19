"""Report cargo observations and jaw progress. Main owns the wheels and route."""

import config


class Gripper:
    def __init__(self, motor, sensors):
        self.motor = motor
        self.sensors = sensors
        self.state = "IDLE"
        self.cargo_pole = None

    def check_cargo(self):
        """Return (left_has_cargo, right_has_cargo) for the configured distance range. e.g. (True, False) if only the left sensor sees a cargo object."""
        min_mm = config.JUNCTION_OBJECT_MIN_MM
        max_mm = config.JUNCTION_OBJECT_MAX_MM

        left_distance = self.sensors.read_left_distance()
        right_distance = self.sensors.read_right_distance()
        left_has_cargo = False
        right_has_cargo = False

        if min_mm <= left_distance <= max_mm:
            left_has_cargo = True
        if min_mm <= right_distance <= max_mm:
            right_has_cargo = True

        return left_has_cargo, right_has_cargo

    def begin_pickup(self):
        """Read Hall once and close the jaw for a north or south package."""
        pole = self.sensors.read_pole()
        if pole in ("NORTH", "SOUTH"):
            self.cargo_pole = pole
            self.motor.close_jaw()
            self.state = "GRIPPING"
        else:
            self.state = pole  # DISTRACTOR: leave the jaw open.

        return self.state

    def begin_drop(self):
        """Main calls this once at the depot."""
        self.motor.open_jaw()
        self.state = "RELEASING"
        self.cargo_pole = None
        return self.state

    def update(self):
        """Return (state, pole). Only a completed pickup includes a pole."""
        if self.state == "GRIPPING":
            if self.sensors.read_touch() == 1:
                self.state = "COMPLETE"

        elif self.state == "RELEASING":
            if self.sensors.read_touch() == 0:
                self.state = "COMPLETE"

        if self.state == "COMPLETE":
            return self.state, self.cargo_pole
        else:
            return self.state, None
