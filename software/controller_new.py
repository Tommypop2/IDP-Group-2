"""Route navigation. LineFollower owns all proportional steering."""

from line_follow import LineFollower
from motor import Motor
from turner import Turner
from straight_controller import StraightController
from reverse_controller import ReverseController
from utime import ticks_ms, ticks_diff
import config as cfg
from typing import Literal


def clamp(a, b):
    return max(-100, min(100, a)), max(-100, min(100, b))


class Controller:
    def __init__(self):
        self.sensors = sensors
        self.follower: LineFollower = follower
        self.left_motor: Motor = follower.left_motor
        self.right_motor: Motor = follower.right_motor
        # Turner stores the arc/alignment loop variables between update calls.
        # LineFollower still owns proportional steering; route choices stay here.
        self.turner = Turner(self)
        self.crossing = StraightController(self)
        self.reverser = ReverseController(self)
        self.route = None
        self.mode = None
        # Only the end of an adjacent NEXT_BRANCH spur needs STOP protection.
        self.branch_stop_guard = False
        self.branch_line_seen = False
        self.branch_black_since = None
    def 