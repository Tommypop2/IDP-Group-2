"""Line Test: Start -> B1L -> Loading Area 4 -> Start."""

from typing import Literal

from machine import Pin, reset_cause
from utime import sleep_ms, ticks_diff, ticks_ms

from config import (
    IR_PINS,
    JAW_SERVO_PIN,
    LEFT_DIR,
    LEFT_PWM,
    RIGHT_DIR,
    RIGHT_PWM,
)
from gripper import Gripper
from led import LEDBlinker
from line_follow import LineFollower
from motor import Motor, ServoMotor
from navigation import Navigator
from sensors import LineSensors
from reset_handler import ResetHandler


def main():
    reset_handler = ResetHandler()
    green_led = Pin(8, Pin.OUT)
    red_led = Pin(16, Pin.OUT)
    if reset_handler.in_reset_state():
        # Turn on red LED when we're in the RESET state
        red_led.on()
        # Busy loop
        while True:
            sleep_ms(20)
    # Wiring comes from config.py; match the actual PicoBot motor directions and IR sensor order.
    left_motor = Motor(LEFT_DIR, LEFT_PWM)
    right_motor = Motor(RIGHT_DIR, RIGHT_PWM)
    sensors = LineSensors(IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(sensors=sensors, follower=follower)

    gripper_motor = ServoMotor(jaw_pin=JAW_SERVO_PIN)
    gripper = Gripper(gripper_motor)
    # Set up LEDs
    blinker = LEDBlinker(Pin(14, Pin.OUT), 1)
    # Important: Place the robot inside the Start/Finish box, facing map north.
    # The route directions are defined in navigation.py.
    state: Literal[
        "GO_TO_PICKUP", "GO_TO_DEPOT", "RETURN_HOME", "PICKUP", "DROP", "FINISHED"
    ] = "GO_TO_PICKUP"
    navigator.set_route(state)

    # These are local stages of the existing PICKUP/DROP tasks, not new route
    # states. Remembering a stage and its start time replaces their sleeps.
    mission_phase = None
    phase_started = None
    finish_started = None

    try:
        # most one control step per iteration, leaving room for future LED or
        # gripper updates here even during a turn, crossing, reverse or pause.
        while True:
            now = ticks_ms()

            # Update blinker as required
            blinker.update(now)

            if state == "PICKUP":
                if mission_phase is None:
                    follower.stop()
                    gripper.begin_pickup()
                    mission_phase = "WAIT_GRIP"
                elif mission_phase == "WAIT_GRIP":
                    result = gripper.update()
                    if result == "COMPLETE":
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
                    result = gripper.update()
                    if result == "COMPLETE":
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
                    if state == "GO_TO_PICKUP":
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
