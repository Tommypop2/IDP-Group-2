"""Follow a white line by adjusting the two motor speeds."""

from config import BASE_LEFT_SPEED, BASE_RIGHT_SPEED, PROPORTIONAL_GAIN


class LineFollower:
    def __init__(self, sensors, left_motor, right_motor):
        self.sensors = sensors
        self.left_motor = left_motor
        self.right_motor = right_motor

        # Base speed and the strength of proportional steering correction.
        self.left_base_speed = BASE_LEFT_SPEED
        self.right_base_speed = BASE_RIGHT_SPEED
        self.proportional_gain = PROPORTIONAL_GAIN

    def update(self, values=None):

        # White = 1, Black = 0。
        number_of_white_sensors = sum(values)

        if number_of_white_sensors == 0:
            self.stop()
            return "LOST"

        if number_of_white_sensors >= 3:
            # navigation.py decides which direction to take at a junction.
            self.stop()
            return "JUNCTION"

        # Negative error means the line is to the left; positive means right
        weights = [-3, -1, 1, 3]
        error = 0
        for sensor_index in range(4):
            error += weights[sensor_index] * values[sensor_index]
        error = error / number_of_white_sensors

        # Proportional control: larger error produces a larger speed difference
        correction = self.proportional_gain * error
        left_speed = max(0, min(100, self.left_base_speed + correction))
        right_speed = max(0, min(100, self.right_base_speed - correction))

        # Normal line following changes forward speeds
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
        self.left_motor.off()
        self.right_motor.off()

