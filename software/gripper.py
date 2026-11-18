"""Jaw commands for main. The state records a command, not a measured position."""


class Gripper:
    def __init__(self, motor):
        self.motor = motor
        self.state = "IDLE"

    def begin_pickup(self):
        """Call once when main decides to pick up the package."""
        self.motor.close_jaw()
        self.state = "CLOSE_REQUESTED"
        return self.state

    def begin_drop(self):
        """Call once when main decides to release the package."""
        self.motor.open_jaw()
        self.state = "OPEN_REQUESTED"
        return self.state
