from motor import Motor
import config as cfg
from utime import sleep_ms


def main():
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)

    # Left Motor Forward
    print("Left Motor Forward")
    left_motor.Forward(50)
    sleep_ms(1000)
    left_motor.off()
    sleep_ms(2000)

    # Right Motor Forward
    print("Right Motor Forward")
    right_motor.Forward(50)
    sleep_ms(1000)
    right_motor.off()
    sleep_ms(2000)

    # Left Motor Reverse
    print("Left Motor Reverse")
    left_motor.Reverse(50)
    sleep_ms(1000)
    left_motor.off()
    sleep_ms(2000)

    # Right Motor Forward
    print("Right Motor Reverse")
    right_motor.Reverse(50)
    sleep_ms(1000)
    right_motor.off()
    sleep_ms(2000)


if __name__ == "__main__":
    main()
