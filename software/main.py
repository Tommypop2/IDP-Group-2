"""Single-slot grip test: inspect B1L; deliver south-pole cargo to Area 4."""

import sys
from typing import Literal

from machine import ADC, I2C, Pin
from utime import sleep_ms, ticks_diff, ticks_ms

from config import (
    CARGO_GREEN_LED_PIN,
    CARGO_RED_LED_PIN,
    HALL_ADC_PIN,
    IR_PINS,
    JAW_SERVO_PIN,
    LEFT_DIR,
    LEFT_PWM,
    LEFT_TOF_I2C,
    LEFT_TOF_SDA,
    LEFT_TOF_SCL,
    RIGHT_DIR,
    RIGHT_PWM,
    RIGHT_TOF_I2C,
    RIGHT_TOF_SDA,
    RIGHT_TOF_SCL,
)
from gripper import Gripper
from led import LEDBlinker
from line_follow import LineFollower
from motor import Motor, ServoMotor
from navigation import Navigator
from sensors import GripperSensors, LineSensors
from reset_handler import ResetHandler

# Same onboard driver location as distance-sensor-test/test.py.
# sys.path.append("/libs/VL53L0X")
from libs.VL53L0X.VL53L0X import VL53L0X


def main():
    print("Running")
    red_led = Pin(CARGO_RED_LED_PIN, Pin.OUT, value=0)
    if ResetHandler().in_reset_state():
        red_led.on()
        while True:
            sleep_ms(20)

    # Wiring comes from config.py; match the actual PicoBot motor directions and IR sensor order.
    left_motor = Motor(LEFT_DIR, LEFT_PWM)
    right_motor = Motor(RIGHT_DIR, RIGHT_PWM)
    sensors = LineSensors(IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(sensors=sensors, follower=follower)

    left_bus = I2C(
        LEFT_TOF_I2C, sda=Pin(LEFT_TOF_SDA), scl=Pin(LEFT_TOF_SCL), freq=100_000,
    )
    right_bus = I2C(
        RIGHT_TOF_I2C, sda=Pin(RIGHT_TOF_SDA), scl=Pin(RIGHT_TOF_SCL), freq=100_000,
    )
    # Without continuous ranging, read() starts a fresh measurement on the selected side.
    gripper_sensors = GripperSensors(
        # TEMP: No distance sensors connected yet so pass None to avoid I2C errors
        # left_distance_sensor=VL53L0X(left_bus),
        # right_distance_sensor=VL53L0X(right_bus),
        None,
        None,
        hall_adc=ADC(Pin(HALL_ADC_PIN)),
    )
    gripper_motor = ServoMotor(jaw_pin=JAW_SERVO_PIN)
    gripper = Gripper(gripper_motor, gripper_sensors)
    # Set up LEDs
    blinker = LEDBlinker(Pin(14, Pin.OUT), 1)
    green_led = Pin(CARGO_GREEN_LED_PIN, Pin.OUT, value=0)
    # Important: Place the robot inside the Start/Finish box, facing map north.
    # The route directions are defined in navigation.py.
    # Split only this test's pickup leg at its final turn. A plain STOP parks
    # on the junction; the original STOP pattern parks at the pickup face.
    pickup_actions = navigator.ROUTES["GO_TO_PICKUP"]
    pickup_turn, pickup_stop = pickup_actions[-2:]
    navigator.ROUTES = navigator.ROUTES.copy()
    navigator.ROUTES["CHECK_B1L"] = pickup_actions[:-2] + ("STOP",)
    navigator.ROUTES["APPROACH_B1L"] = (pickup_stop,)
    state: Literal[
        "CHECK_B1L", "APPROACH_B1L", "GO_TO_DEPOT", "RETURN_HOME",
        "PICKUP", "DROP", "FINISHED"
    ] = "CHECK_B1L"
    navigator.set_route(state)

    # These are local stages of the existing PICKUP/DROP tasks, not new route
    # states. Remembering a stage and its start time replaces their sleeps.
    mission_phase = None
    phase_started = None
    finish_started = None

    try:
        gripper.begin_open()
        opening_at_start = True
        # most one control step per iteration, leaving room for future LED or
        # gripper updates here even during a turn, crossing, reverse or pause.
        while True:
            now = ticks_ms()

            # Update blinker as required
            blinker.update(now)

            if opening_at_start:
                result, _ = gripper.update()
                if result == "COMPLETE":
                    opening_at_start = False

            if state == "PICKUP":
                if mission_phase is None:
                    follower.stop()
                    if opening_at_start:
                        sleep_ms(20)
                        continue
                    result = gripper.begin_pickup()
                    if result == "DISTRACTOR":
                        print("B1L: distractor, jaw left open. Single-slot test finished.")
                        break
                    mission_phase = "WAIT_GRIP"
                elif mission_phase == "WAIT_GRIP":
                    result, pole = gripper.update()
                    if result == "COMPLETE":
                        red_led.value(pole == "NORTH")
                        green_led.value(pole == "SOUTH")
                        if pole == "NORTH":
                            print("NORTH: red depot requested. No red route in this fixed test.")
                            break
                        mission_phase = "START_BACK_OUT"
                    elif result != "GRIPPING":
                        print("Pickup stopped:", result)
                        break

                if mission_phase == "START_BACK_OUT":
                    navigator.left_motor.Reverse(40)
                    navigator.right_motor.Reverse(40)
                    phase_started = ticks_ms()
                    mission_phase = "BACK_OUT"
                elif mission_phase == "BACK_OUT":
                    if ticks_diff(now, phase_started) >= 800:
                        navigator.reverse_to_junction("GO_TO_DEPOT")
                        mission_phase = "REVERSING"
                elif mission_phase == "REVERSING":
                    result = navigator.reverser.update()
                    if result == "FINISHED":
                        print("Heading to Loading Area 4")
                        state = "GO_TO_DEPOT"
                        mission_phase = None
                    elif result != "MOVING":
                        print("Navigation stopped during reverse:", result)
                        break

            elif state == "DROP":
                if mission_phase is None:
                    follower.stop()
                    gripper.begin_drop()
                    mission_phase = "WAIT_RELEASE"
                elif mission_phase == "WAIT_RELEASE":
                    result, _ = gripper.update()
                    if result == "COMPLETE":
                        red_led.off()
                        green_led.off()
                        navigator.left_motor.Reverse(40)
                        navigator.right_motor.Reverse(50)
                        mission_phase = "BACK_OUT"
                        phase_started = ticks_ms()
                    elif result != "RELEASING":
                        print("Drop stopped:", result)
                        break
                elif mission_phase == "BACK_OUT":
                    if ticks_diff(now, phase_started) >= 1500:
                        navigator.reverse_to_junction("RETURN_HOME")
                        mission_phase = "REVERSING"
                elif mission_phase == "REVERSING":
                    result = navigator.reverser.update()
                    if result == "FINISHED":
                        state = "RETURN_HOME"
                        mission_phase = None
                    elif result != "MOVING":
                        print("Navigation stopped during reverse:", result)
                        break

            elif state == "FINISHED":
                # Keep the original final Forward(60)/Forward(70) movement for
                # 2500 ms, but continue servicing the main loop during it.
                if ticks_diff(now, finish_started) >= 2500:
                    print("Back at Start/Finish")
                    break

            else:
                # Main owns navigation dispatch; no action runs an internal
                # loop. Each controller holds its former local timing/state.
                if navigator.mode in ("TURNING", "ALIGNING"):
                    turn_result = navigator.turner.update()
                    result = "MOVING"
                    if turn_result == "ALIGNING":
                        navigator.mode = "ALIGNING"
                    elif turn_result == "FINISHED":
                        navigator.mode = "FOLLOWING"
                        navigator.record_turn_end()
                    elif turn_result == "TURN_FAILED":
                        navigator.record_turn_end()
                        result = turn_result
                elif navigator.mode == "CROSSING":
                    crossing_result = navigator.crossing.update()
                    result = "MOVING"
                    if crossing_result == "FINISHED":
                        navigator.mode = "FOLLOWING"
                        navigator.record_straight_end()
                    elif crossing_result == "LOST":
                        result = "LOST"
                else:
                    # Existing SEEKING/FOLLOWING route and junction handling.
                    result = navigator.update()

                if result == "ARRIVED":
                    if state == "CHECK_B1L":
                        # B rack, facing up the right lane: only the left ToF faces the slot.
                        found = gripper.check_cargo("LEFT")
                        if found is None:
                            print("B1L: no valid distance. Slot remains unchecked.")
                            break
                        if not found:
                            print("B1L: empty. Single-slot test finished.")
                            break
                        state = "APPROACH_B1L"
                        navigator.set_route(state)
                        navigator.turn(pickup_turn)
                    elif state == "APPROACH_B1L":
                        state = "PICKUP"
                    elif state == "GO_TO_DEPOT":
                        state = "DROP"
                    else:
                        state = "FINISHED"
                        navigator.left_motor.Forward(60)
                        navigator.right_motor.Forward(70)
                        finish_started = ticks_ms()
                elif result != "MOVING":
                    # Stop on the same navigation failures as before.
                    print("Navigation stopped:", state, result)
                    break

            # Every previous 20 ms action loop and long sleep now yields here.
            sleep_ms(20)
    finally:
        try:
            follower.stop()
        finally:
            gripper_motor.stop_jaw()


if __name__ == "__main__":
    main()
