"""Interfaces for line trackers, Hall sensor, ToF sensor, and IR receiver."""

from machine import Pin, ADC, I2C
from config import PINS, LINE_THRESHOLDS


class Sensors:
    def __init__(self):
        pass

    def read_line(self):
        """Return the four calibrated line-sensor readings."""
        pass

    def read_magnetic_pole(self):
        pass

    def read_distance(self):
        pass

    def read_traffic_ir(self):
        pass

    def start_pressed(self):
        pass
