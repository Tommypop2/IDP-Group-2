"""M2 AGV main entry point and task-level finite state machine."""

from config import TASK_STATES
from sensors import Sensors
from motor import MotorController
from line_follow import LineFollower
from navigation import Navigator
from gripper import Gripper
from indicators import Indicators


class RobotFSM:
    """Coordinate pickup, delivery, return, and error states."""

    def __init__(self):
        pass

    def change_state(self, new_state):
        pass

    def update(self):
        pass


def main():
    """Initialize components and run the top-level task loop."""
    pass


if __name__ == "__main__":
    main()
