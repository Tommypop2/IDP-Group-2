"""Junction detection, route choice, turning, and target arrival."""

from config import SAFETY_LIMITS


NAV_STATES = (
    "FOLLOW_LINE",
    "DETECT_JUNCTION",
    "TURNING",
    "RECOVER_LINE",
    "STOP_AT_TARGET",
)


class Navigator:
    def __init__(self, sensors, motors, line_follower):
        pass

    def set_target(self, target):
        pass

    def choose_next_pickup(self):
        pass

    def detect_junction(self):
        pass

    def update(self):
        """Perform one non-blocking navigation update."""
        pass
