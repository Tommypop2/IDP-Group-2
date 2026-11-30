"""Standalone physical reverse test using the NEW one-move Controller.

Place the robot at A1L facing east. This test tells Navigator that a red
box has been collected so its first instruction is to back from A1L to
A1L_CORNER; it runs only that first move, then stops. It does not actually
read Hall or operate the gripper. Supervise the test with a clear track.
"""

from utime import sleep_ms
import config as cfg
from controller import Controller
from line_follow import LineFollower
from motor import Motor
from navigation.graph import A1L
from navigation.navigator import Navigator
from sensors import LineSensors


def main():
    sensors = LineSensors(cfg.IR_PINS)
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)
    follower = LineFollower(sensors, left_motor, right_motor)
    navigator = Navigator(A1L, "east")
    navigator.clear_box_polarity()
    navigator.set_state(A1L, "east")
    navigator.set_box_polarity("red")
    controller = Controller(sensors, follower, navigator)
    try:
        instruction = navigator.next_move()
        if instruction is None or instruction[0][0] != "backward":
            raise RuntimeError("Expected A1L reverse move")
        controller.start_next_move()
        while True:
            result = controller.update_motion()
            if result == "MOVE_COMPLETE":
                controller.confirm_move()
                print("Reverse test complete at A1L_CORNER")
                break
            if result != "MOVING":
                print("Reverse test failed:", result)
                break
            sleep_ms(20)
    finally:
        controller.stop()


if __name__ == "__main__":
    main()
