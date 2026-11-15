"""单个电机的最底层 PWM 控制。"""
from machine import Pin, PWM


class Motor:
    def __init__(self, dirPin: int, PWMPin: int):
        # 方向和转速由两个不同的 GPIO 控制。
        self.direction_pin = Pin(dirPin, Pin.OUT)
        self.speed_pwm = PWM(Pin(PWMPin))
        self.speed_pwm.freq(1000)
        self.off()

    def off(self):
        # PWM 占空比为 0，电机停止。
        self.speed_pwm.duty_u16(0)

    def Forward(self, speed=100.0):
        # speed 是百分比，限定在 0～100。
        speed = max(0, min(100, speed))
        self.direction_pin.value(0)
        self.speed_pwm.duty_u16(int(65535 * speed / 100))

    def Reverse(self, speed=60.0):
        speed = max(0, min(100, speed))
        self.direction_pin.value(1)
        self.speed_pwm.duty_u16(int(65535 * speed / 100))
