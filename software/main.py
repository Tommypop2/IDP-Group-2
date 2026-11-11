"""Line Test: drive to B1L, simulate pickup, unload at Area 4, return home."""

from utime import sleep_ms
from config import (
    LEFT_DIR, LEFT_PWM, RIGHT_DIR, RIGHT_PWM, IR_PINS,
    PICKUP_PAUSE_MS, UNLOAD_PAUSE_MS,
)
from motor import Motor
from sensors import LineSensors
from line_follow import LineFollower
from navigation import Navigator


def main():
    # 1. Make sure all motor and sensor GPIO numbers are filled in.
    pins = [LEFT_DIR, LEFT_PWM, RIGHT_DIR, RIGHT_PWM]
    for pin in IR_PINS:
        pins.append(pin)
    if None in pins or len(IR_PINS) != 4:
        raise ValueError("Replace every x in config.py with a real GPIO number")

    # 2. Set up both motors, all four sensors, and the navigation logic.
    left_motor = Motor(LEFT_DIR, LEFT_PWM)
    right_motor = Motor(RIGHT_DIR, RIGHT_PWM)
    sensors = LineSensors(IR_PINS)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(sensors, follower)

    # 3. This test simulates pickup/unloading; no physical gripper is used.
    # main.py selects the task. navigation.py selects junction actions.
    state = "GO_TO_PICKUP"
    navigator.set_route(state)

    try:
        while state != "FINISHED":
            # At the rack: stop for two seconds, then perform a U-turn.
            if state == "PICKUP":
                follower.stop()
                print("At B1L: simulate pickup")
                sleep_ms(PICKUP_PAUSE_MS)
                navigator.uturn()
                state = "GO_TO_DEPOT"
                navigator.set_route(state)

            elif state == "DROP":
                # At Loading Area 4: stop for two seconds, then turn around.
                follower.stop()
                print("At Loading Area 4: simulate unloading")
                sleep_ms(UNLOAD_PAUSE_MS)
                navigator.uturn()
                state = "RETURN_HOME"
                navigator.set_route(state)

            else:
                # While travelling, let Navigator follow the selected route.
                result = navigator.update()
                if result == "ARRIVED":
                    if state == "GO_TO_PICKUP":
                        state = "PICKUP"
                    elif state == "GO_TO_DEPOT":
                        state = "DROP"
                    elif state == "RETURN_HOME":
                        state = "FINISHED"
                        print("Line test complete: returned to Start/Finish")
                elif result != "MOVING":
                    print("Navigation stopped:", result, "during", state)
                    break
                sleep_ms(20)

    finally:
        # Stop both motors even if the program is interrupted.
        follower.stop()


if __name__ == "__main__":
    main()

