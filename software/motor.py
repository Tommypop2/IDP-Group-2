"""Low-level drive motor interface; independent of navigation decisions."""

from machine import Pin, PWM
from config import PINS, MOTOR_SETTINGS


class MotorController:
    def __init__(self):
        pass

    def set_wheel_speeds(self, left, right):
        pass

    def stop(self):
        pass
