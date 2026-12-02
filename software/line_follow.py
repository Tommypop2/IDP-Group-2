"""Follow a white line by adjusting the two motor speeds."""

from motor import Motor
from sensors import LineSensors
from utime import ticks_ms, ticks_diff
from config import (
    BASE_LEFT_SPEED,
    BASE_RIGHT_SPEED,
    REVERSE_LEFT_SPEED,
    REVERSE_RIGHT_SPEED,
    PROPORTIONAL_GAIN,
    REVERSE_PROPORTIONAL_GAIN,
    REVERSE_OVERSHOOT_MS,
    REVERSE_OVERSHOOT_FACTOR,
)


class LineFollower:
    left_motor: Motor
    right_motor: Motor

    def __init__(self, sensors: LineSensors, left_motor: Motor, right_motor: Motor):
        self.sensors = sensors
        self.left_motor = left_motor
        self.right_motor = right_motor

        # Base speed and the strength of proportional steering correction.
        self.left_base_speed = BASE_LEFT_SPEED
        self.right_base_speed = BASE_RIGHT_SPEED
        self.proportional_gain = PROPORTIONAL_GAIN
        self.reverse_proportional_gain = REVERSE_PROPORTIONAL_GAIN
        self.last_reverse_correction = 0
        self.reverse_centered_at = None

    def update(self, values=None, reverse=False, forward_speed_scale=1.0, reverse_overshoot=True, proportional_gain=None, error_offset=0.0):

        # White = 1, Black = 0。
        number_of_white_sensors = sum(values)  # type: ignore

        if number_of_white_sensors == 0:
            self.stop()
            return "LOST"

        if number_of_white_sensors >= 3:
            # navigation.py decides which direction to take at a junction.
            self.stop()
            return "JUNCTION"

        # Negative error means the line is to the left; positive means right
        weights = [-3, -1.5, 1.5, 3]
        error = 0
        for sensor_index in range(4):
            error += weights[sensor_index] * values[sensor_index]  # type: ignore
        error = error / number_of_white_sensors

        # Reverse targets the centre (0110), but briefly keeps a fraction of
        # the previous correction after reaching it to reduce angular offset.
        if reverse:
            if not reverse_overshoot:
                # Timed reverse: use ordinary reverse P correction without
                # retaining any correction after returning to the centre.
                correction = -self.reverse_proportional_gain * error
                self.last_reverse_correction = 0
                self.reverse_centered_at = None
            elif values == [0, 1, 1, 0]:
                if self.last_reverse_correction and self.reverse_centered_at is None:
                    self.reverse_centered_at = ticks_ms()
                if (
                    self.reverse_centered_at is not None
                    and ticks_diff(ticks_ms(), self.reverse_centered_at)
                    < REVERSE_OVERSHOOT_MS
                ):
                    correction = self.last_reverse_correction * REVERSE_OVERSHOOT_FACTOR
                else:
                    correction = 0
                    self.last_reverse_correction = 0
                    self.reverse_centered_at = None
            else:
                correction = -self.reverse_proportional_gain * error
                self.last_reverse_correction = correction
                self.reverse_centered_at = None
        else:
            self.last_reverse_correction = 0
            self.reverse_centered_at = None
            # Optionally use a separate forward gain for a rack branch.
            gain = self.proportional_gain if proportional_gain is None else proportional_gain
            # A positive error_offset makes the robot hold the line slightly
            # to its right, i.e. ride left of the line (forward only).
            correction = gain * (error - error_offset)
        # Forward speed scaling affects only base PWM. A caller may explicitly
        # select a different proportional gain for the rack-branch approach.
        left_base = REVERSE_LEFT_SPEED if reverse else self.left_base_speed * forward_speed_scale
        right_base = REVERSE_RIGHT_SPEED if reverse else self.right_base_speed * forward_speed_scale
        left_speed = max(0, min(100, left_base + correction))
        right_speed = max(0, min(100, right_base - correction))

        # Both wheels reverse, with their speed difference reversed as well.
        if reverse:
            self.left_motor.Reverse(left_speed)
            self.right_motor.Reverse(right_speed)
        else:
            # Apply the unchanged P correction to the selected base speeds.
            self.left_motor.Forward(left_speed)
            self.right_motor.Forward(right_speed)
        return "FOLLOWING"

    def turn_left(self, speed=30):
        # left wheel reverses and right wheel moves forward
        self.left_motor.Reverse(speed)
        self.right_motor.Forward(speed)

    def turn_right(self, speed=30):
        # left wheel moves forward and right wheel reverses
        self.left_motor.Forward(speed)
        self.right_motor.Reverse(speed)

    def stop(self):
        # Stop both motors
        self.last_reverse_correction = 0
        self.reverse_centered_at = None
        self.left_motor.off()
        self.right_motor.off()
