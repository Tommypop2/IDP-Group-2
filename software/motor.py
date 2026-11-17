"""Low-level PWM control for a single motor."""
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
