"""PWM control for the drive motors, jaw and lift."""
import config as cfg
from machine import Pin, PWM
from utime import ticks_ms, ticks_add, ticks_diff, sleep_ms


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
    """Control the jaw and, when a lift pin is supplied, the lift."""

    # PWM duty values for 0 and 270 degrees at 50 Hz.
    MIN_DUTY = 1638 # 0 degrees
    MAX_DUTY = 8192 # 270 degrees

    def __init__(self, jaw_pin, lift_pin=None):
        self.jaw_pin = Pin(jaw_pin, Pin.OUT, value=0) if jaw_pin is not None else None
        self.jaw_pwm = None
        self.jaw_angle = cfg.JAW_OPEN_ANGLE  # Physical startup position, not a reading.
        self.jaw_target = None
        self.jaw_phase = "idle"
        self.lift_ready_at = None
        self.lift_pwm = None
        self.lift_pin = lift_pin
        if lift_pin is not None and self.jaw_pin is not None:
            self.lift_pwm = PWM(Pin(lift_pin), freq=50, duty_u16=0)

    def open_jaw(self):
        self._request_jaw(cfg.JAW_OPEN_ANGLE)

    def close_jaw(self):
        self._request_jaw(cfg.JAW_CLOSE_ANGLE)

    def _request_jaw(self, target):
        if self.jaw_pin is None:
            raise ValueError("Jaw is disconnected in lift-only mode")
        if self.jaw_phase != "idle":
            if target == self.jaw_target:
                return
            raise RuntimeError("Wait for the current jaw movement to finish")
        self.jaw_target = target
        self.jaw_phase = "waiting"
        self.update_jaw()

    def update_jaw(self):
        """Advance once per control tick. True means the jaw command has finished."""
        now = ticks_ms()
        if self.jaw_phase == "idle":
            return True
        if self.jaw_phase == "waiting":
            if self.lift_ready_at is not None and ticks_diff(now, self.lift_ready_at) < 0:
                return False
            self.lift_ready_at = None
            self.jaw_pwm = PWM(self.jaw_pin, freq=50, duty_u16=0)
            self.jaw_phase = "moving"
            self.phase_started = now
        elapsed = ticks_diff(now, self.phase_started)
        if self.jaw_phase == "moving":
            progress = min(elapsed / cfg.JAW_TRAVEL_MS, 1)
            angle = self._eased_angle(self.jaw_angle, self.jaw_target, progress)
            self._set_angle(self.jaw_pwm, angle)
            if progress == 1:
                self.jaw_angle = self.jaw_target
                self.jaw_phase = "holding"
                self.phase_started = now
        elif self.jaw_phase == "holding" and elapsed >= 100:
            self.jaw_pwm.duty_u16(0)
            self.jaw_phase = "releasing"
            self.phase_started = ticks_ms()
        elif self.jaw_phase == "releasing" and elapsed >= cfg.SERVO_PWM_RELEASE_MS:
            self._disable_jaw()
        return self.jaw_phase == "idle"

    def _disable_jaw(self):
        self.jaw_pwm.deinit()
        self.jaw_pin.init(Pin.OUT, value=0)
        self.jaw_pwm = None
        self.jaw_phase = "idle"

    def stop_jaw(self):
        """Shutdown path, including a main-loop exception mid-movement."""
        if self.jaw_pwm is not None:
            self.jaw_pwm.duty_u16(0)
            sleep_ms(cfg.SERVO_PWM_RELEASE_MS)
            self._disable_jaw()
        self.jaw_phase = "idle"

    @staticmethod
    def _eased_angle(start, target, progress):
        eased = progress * progress * (3 - 2 * progress)
        return start + (target - start) * eased

    def lift_up(self, start_angle=None):
        if self.jaw_pin is None:
            return self._move_lift_only(start_angle, cfg.LIFT_UPPER_ANGLE)
        if start_angle is not None:
            raise ValueError("Use lift-only mode for a known-start bench stroke")
        self._command_lift(cfg.LIFT_UPPER_ANGLE)

    def lift_down(self, start_angle=None):
        if self.jaw_pin is None:
            return self._move_lift_only(start_angle, cfg.LIFT_LOWER_ANGLE)
        if start_angle is not None:
            raise ValueError("Use lift-only mode for a known-start bench stroke")
        self._command_lift(cfg.LIFT_LOWER_ANGLE)

    def _move_lift_only(self, start, target):
        """One supported bench stroke from an observed endpoint. Return timing in ms."""
        if self.lift_pin is None or start is None or start not in (cfg.LIFT_LOWER_ANGLE, cfg.LIFT_UPPER_ANGLE):
            raise ValueError("Confirm a lift pin and physical starting endpoint first")
        pin = Pin(self.lift_pin, Pin.OUT, value=0)
        pwm = PWM(pin, freq=50, duty_u16=0)
        try:
            began = ticks_ms()
            while True:
                elapsed = ticks_diff(ticks_ms(), began)
                progress = min(elapsed / cfg.LIFT_TRAVEL_MS, 1)
                self._set_angle(pwm, self._eased_angle(start, target, progress))
                if progress == 1:
                    break
                sleep_ms(min(20, cfg.LIFT_TRAVEL_MS - elapsed))
            sleep_ms(100)
        finally:
            pwm.duty_u16(0)
            zero_at = ticks_ms()
            sleep_ms(cfg.SERVO_PWM_RELEASE_MS)
            pwm.deinit()
            pin.init(Pin.OUT, value=0)
        return elapsed, ticks_diff(ticks_ms(), zero_at)

    def _command_lift(self, angle):
        if self.jaw_phase != "idle":
            raise RuntimeError("Wait for the jaw before moving the lift")
        if cfg.LIFT_SETTLE_MS is None or cfg.LIFT_SETTLE_MS <= 0:
            raise ValueError("Calibrate LIFT_SETTLE_MS before running the gripper sequence")
        self._set_angle(self.lift_pwm, angle)
        self.lift_ready_at = ticks_add(ticks_ms(), cfg.LIFT_SETTLE_MS)

    def _set_angle(self, pwm, angle):
        """Convert the target angle to a PWM duty value."""
        #-----delete after testing-----#
        if pwm is None:
            raise ValueError("Set the lift pin before using the lift servo")
        if angle is None:
            raise ValueError("Set the servo angle in config.py before moving")
        #------------------------------
        duty = self.MIN_DUTY + (angle / 270) * (self.MAX_DUTY - self.MIN_DUTY)
        pwm.duty_u16(int(duty))
