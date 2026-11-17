"""Line Test: Start -> B1L -> Loading Area 4 -> Start."""

from typing import Literal

from utime import sleep_ms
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

    try:
        while state != "FINISHED":
            if state == "PICKUP":
                # At the end of the B1L line: temporarily stop instead of using the gripper to pick up.
                follower.stop()
                print("At B1L: simulated pickup")
                sleep_ms(PICKUP_PAUSE_MS)
                # Back out to the four-white junction and turn LEFT there.
                # Drive both motors back for a bit to get onto line
                navigator.left_motor.Reverse(40)
                navigator.right_motor.Reverse(40)
                sleep_ms(800)
                result = navigator.reverse_to_junction("GO_TO_DEPOT")
                if result != "MOVING":
                    print("Navigation stopped during reverse:", result)
                    break
                state = "GO_TO_DEPOT"

            elif state == "DROP":
                # At the end of the Loading Area 4 line: stop instead of unloading.
                follower.stop()
                print("At Loading Area 4: simulated unloading")
                sleep_ms(UNLOAD_PAUSE_MS)
                # TODO: Fix this shit
                navigator.left_motor.Reverse(40)
                navigator.right_motor.Reverse(50)
                sleep_ms(1500)
                # Back out to the four-white junction and turn LEFT there.
                result = navigator.reverse_to_junction("RETURN_HOME")
                if result != "MOVING":
                    print("Navigation stopped during reverse:", result)
                    break
                state = "RETURN_HOME"

            else:
                # Navigator handles junction counting, turning, and regular line following.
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
                        sleep_ms(2500)
                        print("Back at Start/Finish")
                elif result != "MOVING":
                    # Stop running if the line is lost or a timeout occurs; finally always stops the motors.
                    print("Navigation stopped:", state, result)
                    break
                sleep_ms(20)
    finally:
        follower.stop()


if __name__ == "__main__":
    main()
