"""PWM control for the drive motors, jaw and lift."""
import config as cfg
from machine import Pin, PWM
from utime import ticks_ms, ticks_diff, sleep_ms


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
    """Drive one 270-degree servo. Call update() on each control tick."""

    MIN_DUTY = 1638  # 0 degrees at 50 Hz
    MAX_DUTY = 8192  # 270 degrees at 50 Hz
    SETTLE_MS = 100

    def __init__(self, pin, travel_ms):
        self.pin = Pin(pin, Pin.OUT, value=0)
        self.travel_ms = travel_ms
        self.pwm = None
        self.target_angle = None
        self.phase = "idle"

    def move_to(self, angle):
        """Send the target angle immediately, then allow time for physical travel."""
        if self.phase != "idle":
            return
        duty = self.MIN_DUTY + (angle / 270) * (self.MAX_DUTY - self.MIN_DUTY)
        self.pwm = PWM(self.pin, freq=50, duty_u16=int(duty))
        self.target_angle = angle
        self.phase = "moving"
        self.phase_started = ticks_ms()

    def update(self):
        """Report completion after travel, settling and PWM release."""
        if self.phase == "idle":
            return True
        elapsed = ticks_diff(ticks_ms(), self.phase_started)
        if self.phase == "moving" and elapsed >= self.travel_ms + self.SETTLE_MS:
            self.pwm.duty_u16(0)
            self.phase = "releasing"
            self.phase_started = ticks_ms()
        elif self.phase == "releasing" and elapsed >= cfg.SERVO_PWM_RELEASE_MS:
            self._disable_pwm()
            self.phase = "idle"
        return self.phase == "idle"

    def at_angle(self, angle):
        """True once the command to this angle has finished."""
        return self.phase == "idle" and self.target_angle is not None and self.target_angle == angle

    def _disable_pwm(self):
        self.pwm.deinit()
        self.pin.init(Pin.OUT, value=0)
        self.pwm = None

    def stop(self):
        if self.pwm is not None:
            self.pwm.duty_u16(0)
            sleep_ms(cfg.SERVO_PWM_RELEASE_MS)
            self._disable_pwm()
        self.phase = "idle"
        self.target_angle = None
