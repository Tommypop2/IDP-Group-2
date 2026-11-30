"""Manually calibrate the jaw from the Pico serial terminal."""

import config as cfg
from motor import ServoMotor
from servo_calibration import calibrate


def main():
    jaw = ServoMotor(cfg.JAW_SERVO_PIN, cfg.JAW_TRAVEL_MS)
    try:
        calibrate("Jaw", jaw.move_to, jaw.update)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        jaw.stop()


if __name__ == "__main__":
    main()
