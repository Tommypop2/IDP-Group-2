"""Level 1 hardware entry point.

Navigator owns destinations, rack order and stop conditions. Controller owns
all execution coordination (motion, Hall, gripper, LEDs, cargo updates).
This file only assembles hardware, ticks the Controller and cleans up safely.
"""

from machine import Pin
from timer import Timer
from utime import sleep_ms, ticks_ms

import config as cfg
from controller import Controller
from gripper import Gripper
from hall import CargoPoleSource, validate_hall_mode
from led import LEDBlinker
from line_follow import LineFollower
from motor import Motor, ServoMotor
from navigation.graph import START, AbsoluteDirection
from navigation.navigator import Navigator
from reset_handler import ResetHandler
from sensors import LineSensors
from navigation.graph import A2L
from navigation.graph import RED_DEPOT_1_CORNER


def make_controller(
    gripper,
    hall_source,
    red_led,
    green_led,
    timer: Timer,
    # position=RED_DEPOT_1_CORNER,
    position=START,
    orientation: AbsoluteDirection = "north",
):
    """Assemble hardware-dependent Controller with one shared Navigator."""
    sensors = LineSensors(cfg.IR_PINS)
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(position, orientation)
    return Controller(
        sensors,
        follower,
        navigator,
        timer,
        gripper,
        hall_source,
        red_led,
        green_led,
        initial_node=position,
    )


def main():
    validate_hall_mode()
    red_led = Pin(cfg.CARGO_RED_LED_PIN, Pin.OUT, value=0)
    if ResetHandler().in_reset_state():
        red_led.on()
        print("Reset hold active; motors not started")
        return
    timer = Timer(5 * 60 * 1000, cold_boot=ResetHandler().is_cold_boot())
    controller = None
    jaw = None
    lift = None
    green_led = None
    try:
        jaw = ServoMotor(cfg.JAW_SERVO_PIN, cfg.JAW_TRAVEL_MS)
        lift = ServoMotor(cfg.LIFT_SERVO_PIN, cfg.LIFT_TRAVEL_MS)
        gripper = Gripper(jaw, lift)
        hall_source = CargoPoleSource()
        green_led = Pin(cfg.CARGO_GREEN_LED_PIN, Pin.OUT, value=0)
        controller = make_controller(gripper, hall_source, red_led, green_led, timer)
        blinker = LEDBlinker(Pin(14, Pin.OUT), 1)
        print("Level 1 / Controller-coordinated, HALL_MODE:", cfg.HALL_MODE)
        if cfg.HALL_MODE == "DISABLED":
            print("ROUTE-ONLY: no cargo identification or gripping")
        if controller.start() != "RUNNING":
            return
        while True:
            blinker.update(ticks_ms())
            result = controller.update()
            if result == "COMPLETE":
                break
            if result == "FAILED":
                print("Level 1 stopped:", controller.error)
                break
            if controller.phase == "READ_HALL" and cfg.HALL_MODE == "REAL":
                sleep_ms(cfg.HALL_SAMPLE_INTERVAL_MS)
            else:
                sleep_ms(20)
    finally:
        if controller is not None:
            controller.stop()
        red_led.off()
        if green_led is not None:
            green_led.off()
        if jaw is not None:
            try:
                jaw.stop()
            finally:
                if lift is not None:
                    lift.stop()
        elif lift is not None:
            lift.stop()


if __name__ == "__main__":
    main()
