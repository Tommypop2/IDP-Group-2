from line_follow import LineFollower
from motor import Motor
import config as cfg
from navigation import Navigator
from sensors import LineSensors
from utime import sleep_ms


def main():
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)
    sensors = LineSensors(cfg.IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(sensors, follower)


    while True:
        values = sensors.read()
        follower.update(values, reverse=True)
        sleep_ms(20)


if __name__ == "__main__":
    main()
