"""Line Test: Start -> B1L -> Loading Area 4 -> Start."""

from typing import Literal

from utime import ticks_ms, ticks_diff, sleep_ms
from config import (
    LEFT_DIR,
    LEFT_PWM,
    RIGHT_DIR,
    RIGHT_PWM,
    IR_PINS,
    PICKUP_PAUSE_MS,
    UNLOAD_PAUSE_MS,
)
from motor import Motor
from sensors import LineSensors
from line_follow import LineFollower
from navigation import Navigator


def main():
    # Wiring comes from config.py; match the actual PicoBot motor directions and IR sensor order.
    left_motor = Motor(LEFT_DIR, LEFT_PWM)
    right_motor = Motor(RIGHT_DIR, RIGHT_PWM)
    sensors = LineSensors(IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(sensors=sensors, follower=follower)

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
        # The only long-running loop in the program. Every controller runs at
        # most one control step per iteration, leaving room for future LED or
        # gripper updates here even during a turn, crossing, reverse or pause.
        while True:
            now = ticks_ms()

            # Future always-on tasks (for example LEDs) can run here.

            if state == "PICKUP":
                if mission_phase is None:
                    # Exactly the original simulated pickup: stop first,
                    # announce the location, and wait PICKUP_PAUSE_MS.
                    follower.stop()
                    print("At B1L: simulated pickup")
                    mission_phase = "PAUSE"
                    phase_started = ticks_ms()
                elif mission_phase == "PAUSE":
                    if ticks_diff(now, phase_started) >= PICKUP_PAUSE_MS:
                        # Original initial back-out: both motors reverse 40
                        # for 800 ms before sensor-guided reversing begins.
                        navigator.left_motor.Reverse(40)
                        navigator.right_motor.Reverse(40)
                        mission_phase = "BACK_OUT"
                        phase_started = ticks_ms()
                elif mission_phase == "BACK_OUT":
                    if ticks_diff(now, phase_started) >= 800:
                        navigator.reverse_to_junction("GO_TO_DEPOT")
                        mission_phase = "REVERSING"
                elif mission_phase == "REVERSING":
                    result = navigator.reverser.update()
                    if result == "FINISHED":
                        state = "GO_TO_DEPOT"
                        mission_phase = None
                    elif result != "MOVING":
                        print("Navigation stopped during reverse:", result)
                        break

            elif state == "DROP":
                if mission_phase is None:
                    follower.stop()
                    print("At Loading Area 4: simulated unloading")
                    mission_phase = "PAUSE"
                    phase_started = ticks_ms()
                elif mission_phase == "PAUSE":
                    if ticks_diff(now, phase_started) >= UNLOAD_PAUSE_MS:
                        # Preserve the different left/right back-out speeds
                        # and the original 1500 ms open-loop reverse period.
                        navigator.left_motor.Reverse(40)
                        navigator.right_motor.Reverse(50)
                        mission_phase = "BACK_OUT"
                        phase_started = ticks_ms()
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
        follower.stop()


if __name__ == "__main__":
    main()
