from line_follow import LineFollower
from motor import Motor
import config as cfg
from software.Controller import Controller
from sensors import LineSensors
from utime import sleep_ms


def main():
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)
    sensors = LineSensors(cfg.IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Controller(sensors, follower)


    navigator.left_motor.Reverse(cfg.REVERSE_LEFT_SPEED)
    navigator.right_motor.Reverse(cfg.REVERSE_RIGHT_SPEED)
    while True:
        values = sensors.read()
        state = follower.update(values, reverse=True)
        if state == "JUNCTION":
            print("Reached junction while reversing")
            break
        sleep_ms(20)


if __name__ == "__main__":
    main()
