"""Manually calibrate the lift from the Pico serial terminal."""

import config as cfg
from motor import ServoMotor
from servo_calibration import calibrate


def main():
    lift = ServoMotor(cfg.LIFT_SERVO_PIN, cfg.LIFT_TRAVEL_MS)
    try:
        calibrate("Lift", lift.move_to, lift.update)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        lift.stop()


if __name__ == "__main__":
    main()
