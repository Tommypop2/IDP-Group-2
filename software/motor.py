"""PWM control for the drive motors and the jaw servo."""
import config as cfg
from machine import Pin, PWM


class Motor:
    def __init__(self, dirPin: int, PWMPin: int):
        # Motor direction and speed are controlled by two separate GPIO pins.
        self.direction_pin = Pin(dirPin, Pin.OUT)
        self.speed_pwm = PWM(Pin(PWMPin))
        self.speed_pwm.freq(1000)
        self.off()

    def off(self):
        # A PWM duty cycle of zero stops the motor.
        self.speed_pwm.duty_u16(0)

    def Forward(self, speed=100.0):
        # Speed is a percentage, clamped to the range 0 to 100.
        speed = max(0, min(100, speed))
        self.direction_pin.value(0)
        self.speed_pwm.duty_u16(int(65535 * speed / 100))

    def Reverse(self, speed=60.0):
        speed = max(0, min(100, speed))
        self.direction_pin.value(1)
        self.speed_pwm.duty_u16(int(65535 * speed / 100))


class ServoMotor:
    """Open and close the jaw using a single PWM pin."""

    # PWM duty values for 0 and 270 degrees at 50 Hz.
    MIN_DUTY = 1638 # 0 degrees
    MAX_DUTY = 8192 # 270 degrees

    def __init__(self, jaw_pin):
        self.jaw_pwm = PWM(Pin(jaw_pin))
        self.jaw_pwm.freq(50)

    def open_jaw(self):
        self._set_angle(cfg.JAW_OPEN_ANGLE)

    def close_jaw(self):
        self._set_angle(cfg.JAW_CLOSE_ANGLE)

    def _set_angle(self, angle):
        """Convert the target angle to a PWM duty value."""
        duty = self.MIN_DUTY + (angle / 270) * (self.MAX_DUTY - self.MIN_DUTY)
        self.jaw_pwm.duty_u16(int(duty))
