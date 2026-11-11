"""Control the direction and speed of a single motor."""

from machine import Pin, PWM


class Motor:
    def __init__(self, dirPin, PWMPin):
        # One GPIO controls direction; the other controls speed using PWM.
        self.direction_pin = Pin(dirPin, Pin.OUT)
        self.speed_pwm = PWM(Pin(PWMPin))
        self.speed_pwm.freq(1000)
        self.off()

    def off(self):
        # A zero PWM duty cycle stops the motor.
        self.speed_pwm.duty_u16(0)

    def Forward(self, speed=35):
        # Keep speed within the 0-100 percentage range.
        speed = max(0, min(100, speed))
        self.direction_pin.value(0)
        self.speed_pwm.duty_u16(int(65535 * speed / 100))

    def Reverse(self, speed=30):
        speed = max(0, min(100, speed))
        self.direction_pin.value(1)
        self.speed_pwm.duty_u16(int(65535 * speed / 100))

