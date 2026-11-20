"""Report cargo observations and jaw progress. Main owns the wheels and route."""

import config


class Gripper:
    def __init__(self, motor, sensors):
        self.motor = motor
        self.sensors = sensors
        self.state = "IDLE"
        self.cargo_pole = None
        self.pickup_level = None

    def check_cargo(self):
        """Return (left_has_cargo, right_has_cargo, level) from one junction scan."""
        min_mm = config.JUNCTION_OBJECT_MIN_MM
        max_mm = config.JUNCTION_OBJECT_MAX_MM
        left_mm = self.sensors.read_left_distance()
        right_mm = self.sensors.read_right_distance()

        left_has_cargo = min_mm <= left_mm <= max_mm
        right_has_cargo = min_mm <= right_mm <= max_mm
        # Only level 1 has a wall closer than the cargo range.
        if left_mm < min_mm or right_mm < min_mm:
            level = 1
        else:
            level = 2
        return left_has_cargo, right_has_cargo, level

    def _set_lift_level(self, level):
        if level == 1:
            self.motor.lift_up()
        else:
            self.motor.lift_down()

    def begin_pickup(self, level):
        """Set the lift height (1: raised, 2: ground), then read Hall immediately."""
        self.pickup_level = level
        self._set_lift_level(level)

        self.cargo_pole = None
        pole = self.sensors.read_pole()
        if pole in ("NORTH", "SOUTH"):
            self.cargo_pole = pole
            self.motor.close_jaw()
            self.state = "GRIPPING"
        else:
            if self.pickup_level == 2:
                self.motor.lift_up()
            self.pickup_level = None
            self.state = pole
        return self.state

    def begin_drop(self, level):
        """Command the drop height, then open the jaw without waiting."""
        self._set_lift_level(level)
        self.motor.open_jaw()
        self.state = "RELEASING"
        return self.state

    def update(self):
        """Wait for the jaw trajectory and PWM release before advancing."""
        if not self.motor.update_jaw():
            return self.state, None
        if self.state == "GRIPPING" and self.motor.jaw_angle == config.JAW_CLOSE_ANGLE:
            if self.pickup_level == 2:
                self.motor.lift_up()
            self.pickup_level = None
            self.state = "COMPLETE"

        elif self.state == "RELEASING" and self.motor.jaw_angle == config.JAW_OPEN_ANGLE:
            self.cargo_pole = None
            self.state = "COMPLETE"

        if self.state == "COMPLETE":
            return self.state, self.cargo_pole
        return self.state, None
