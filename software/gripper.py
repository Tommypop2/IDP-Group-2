"""Track jaw progress during pickup and release. Main owns the wheels and route."""

import config


class Gripper:
    def __init__(self, motor):
        self.motor = motor
        self.state = "IDLE"

    def begin_pickup(self):
        """Close the jaw at the fixed pickup point."""
        self.motor.close_jaw()
        self.state = "GRIPPING"
        return self.state

    def begin_drop(self):
        """Open the jaw to release cargo."""
        self.motor.open_jaw()
        self.state = "RELEASING"
        return self.state

    def update(self):
        """Wait for the jaw trajectory and PWM release before advancing."""
        if not self.motor.update_jaw():
            return self.state
        if self.state == "GRIPPING" and self.motor.jaw_angle == config.JAW_CLOSE_ANGLE:
            self.state = "COMPLETE"

        elif self.state == "RELEASING" and self.motor.jaw_angle == config.JAW_OPEN_ANGLE:
            self.state = "COMPLETE"

        return self.state
