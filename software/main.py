"""Line Test: Start -> B1L -> Loading Area 4 -> Start."""

from typing import Literal
from machine import ADC, Pin

from utime import ticks_ms, ticks_diff, sleep_ms
from config import (
    LEFT_DIR,
    LEFT_PWM,
    RIGHT_DIR,
    RIGHT_PWM,
    IR_PINS,
    JAW_SERVO_PIN,
    LIFT_SERVO_PIN,
    HALL_ADC_PIN,
)
from motor import Motor, ServoMotor
from sensors import LineSensors, GripperSensors
from gripper import Gripper
from line_follow import LineFollower
from navigation import Navigator


def main():
    # Wiring comes from config.py; match the actual PicoBot motor directions and IR sensor order.
    left_motor = Motor(LEFT_DIR, LEFT_PWM)
    right_motor = Motor(RIGHT_DIR, RIGHT_PWM)
    sensors = LineSensors(IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(sensors=sensors, follower=follower)

    gripper_motor = ServoMotor(jaw_pin=JAW_SERVO_PIN, lift_pin=LIFT_SERVO_PIN)
    gripper_sensors = GripperSensors(
        left_distance_sensor=None,
        right_distance_sensor=None,
        hall_adc=ADC(Pin(HALL_ADC_PIN)),
    )
    gripper = Gripper(gripper_motor, gripper_sensors)
    pickup_level = 1  # Fixed-route test: 1 = upper pickup, 2 = lower pickup.
    cargo_pole = None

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

            # Future always-on tasks (for example LEDs) can run here.

            if state == "PICKUP":
                if mission_phase is None:
                    follower.stop()
                    result = gripper.begin_pickup(level=pickup_level)
                    if result == "GRIPPING":
                        mission_phase = "WAIT_GRIP"
                    elif result == "DISTRACTOR":
                        cargo_pole = None
                        mission_phase = "START_BACK_OUT"
                    else:
                        print("Pickup stopped:", result)
                        break
                elif mission_phase == "WAIT_GRIP":
                    result, pole = gripper.update()
                    if result == "COMPLETE":
                        cargo_pole = pole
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
                        if cargo_pole is None:
                            # Back on the line. This test has no second pickup branch.
                            print("Distractor skipped; fixed-route test finished")
                            break
                        print("Carrying", cargo_pole, "to Loading Area 4")
                        state = "GO_TO_DEPOT"
                        mission_phase = None
                    elif result != "MOVING":
                        print("Navigation stopped during reverse:", result)
                        break

            elif state == "DROP":
                if mission_phase is None:
                    follower.stop()
                    gripper.begin_drop(level=2)
                    mission_phase = "WAIT_RELEASE"
                elif mission_phase == "WAIT_RELEASE":
                    result, _ = gripper.update()
                    if result == "COMPLETE":
                        cargo_pole = None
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
