"""Run main() in the Pico terminal, or main(gpio) with the wired lift GPIO."""

import config as cfg
from motor import ServoMotor
from servo_calibration import calibrate


def main(gpio=None):
    if gpio is None:
        gpio = cfg.LIFT_SERVO_PIN
    if gpio is None:
        print("Pass the wired lift GPIO to main(gpio), or set LIFT_SERVO_PIN in config.py.")
        return
    lift = ServoMotor(gpio, cfg.LIFT_TRAVEL_MS)
    try:
        calibrate("Lift", lift.move_to, lift.update)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        lift.stop()


if __name__ == "__main__":
    main()
