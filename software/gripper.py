"""Package pickup and release mechanism interfaces."""

from machine import Pin, PWM
from config import PINS, SAFETY_LIMITS


class Gripper:
    def __init__(self, sensors):
        pass

    def begin_pickup(self, rack_level):
        pass

    def update_pickup(self):
        pass

    def begin_drop(self):
        pass

    def update_drop(self):
        pass

    def stop(self):
        pass
