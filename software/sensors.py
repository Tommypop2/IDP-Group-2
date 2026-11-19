"""Line sensors for navigation and touch, distance and Hall readings for the gripper."""
from typing import Literal
import config as cfg

from machine import Pin
from utime import ticks_ms, ticks_diff


class LineSensors:
    def __init__(self, pins):
        # Fixed order: [far left, middle left, middle right, far right].
        self.sensors = []
        for pin in pins:
            self.sensors.append(Pin(pin, Pin.IN))

        # Save one sample every 100 ms, keeping at most 30 samples (about 3 seconds).
        # History is kept in memory only and is lost when the Pico restarts.
        self.history = []
        self.last_log_time = ticks_ms()
        self.last_white_direction = None

    def read(self):
        # All navigation decisions use these values without additional sensor reads.
        values: list[Literal[0,1]] = []
        for sensor in self.sensors:
            values.append(sensor.value())

        # Track which side the white line was last closer to for turn debugging.
        # All-black or left-right-symmetric readings do not overwrite that direction.
        left_score = 3 * values[0] + values[1]
        right_score = values[2] + 3 * values[3]
        if left_score > right_score:
            self.last_white_direction = "LEFT"
        elif right_score > left_score:
            self.last_white_direction = "RIGHT"

        now = ticks_ms()
        if ticks_diff(now, self.last_log_time) >= 100:
            self.history.append(values[:])
            if len(self.history) > 30:
                self.history.pop(0)
            self.last_log_time = now
            print("IR:", values)
        return values
    def bits(self):
        """Current sensor readings as a 4-bit string"""
        return "".join(str(v) for v in self.read())


class GripperSensors:
    """Read side-facing distances, jaw contact and the pickup Hall sensor."""

    def __init__(self, touch_pin, left_distance_sensor, right_distance_sensor, hall_adc):
        self.touch_pin = touch_pin
        self.left_distance_sensor = left_distance_sensor
        self.right_distance_sensor = right_distance_sensor
        self.hall_adc = hall_adc

    def read_touch(self):
        """Return 1 when the jaw touches the package, or 0 otherwise."""
        return self.touch_pin.value()

    def read_left_distance(self):
        """Return the distance in mm on the left side of the vehicle."""
        return self.left_distance_sensor.read()

    def read_right_distance(self):
        """Return the distance in mm on the right side of the vehicle."""
        return self.right_distance_sensor.read()

    def read_hall(self):
        """Return the raw Hall ADC reading (0 to 65535), as in the Hall test."""
        return self.hall_adc.read_u16()

    def read_pole(self):
        """Classify a known object only when stopped close to it at pickup."""
        north = cfg.HALL_NORTH_MIN
        south = cfg.HALL_SOUTH_MAX
        if north is None or south is None or south >= north:
            return "UNKNOWN"

        reading = self.read_hall()
        if reading >= north:
            return "NORTH"
        if reading <= south:
            return "SOUTH"
        return "DISTRACTOR"
