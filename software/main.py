"""Level 1 mission with dynamic routes and the original simple reverse controller.

Only the main control loop is continuously running. Hall readings are optional:
with HALL_MODE=DISABLED the robot visits all slots but DOES NOT classify cargo.
"""

from machine import Pin
from utime import sleep_ms, ticks_diff, ticks_ms

import config as cfg
from gripper import Gripper
from hall import CargoPoleSource, validate_hall_mode
from led import LEDBlinker
from mission_navigation import (
    begin_back_out,
    forward_follow_before_short_turn,
    make_navigator,
    navigation_step,
    start_leg,
    timed_reverse_line_follow,
)
from motor import ServoMotor
from reset_handler import ResetHandler
from routes import DEPOT_FOR_POLE, RACK_AT_DEPOT, LevelOneTraversal, route_for


def main():
    validate_hall_mode()
    red_led = Pin(cfg.CARGO_RED_LED_PIN, Pin.OUT, value=0)
    if ResetHandler().in_reset_state():
        # Abort safely instead of entering a second endless waiting loop.
        red_led.on()
        print("Reset hold active; no motors started")
        return

    navigator = make_navigator()
    jaw = ServoMotor(cfg.JAW_SERVO_PIN, cfg.JAW_TRAVEL_MS)
    lift = ServoMotor(cfg.LIFT_SERVO_PIN, cfg.LIFT_TRAVEL_MS)
    cargo_source = CargoPoleSource()
    gripper = Gripper(jaw, lift)
    green_led = Pin(cfg.CARGO_GREEN_LED_PIN, Pin.OUT, value=0)
    blinker = LEDBlinker(Pin(14, Pin.OUT), 1)

    traversal = LevelOneTraversal()
    rack_level = "lower"  # LevelOneTraversal visits only lower-rack pickup spurs.
    destination = traversal.next_destination()
    phase = "PREPARING_AT_START"
    pickup = None
    next_destination = None
    back_out_started = None
    back_out_ms = None
    follow_started = None
    hall_wait_started = None
    hall_last_pole = None
    direct_short_turn = False

    print("Level 1 HALL_MODE:", cfg.HALL_MODE)
    if cfg.HALL_MODE == "DISABLED":
        print("ROUTE-ONLY MODE: slots visited, NOT Hall-checked; jaw stays open")

    try:
        gripper.prepare_pickup(rack_level)

        while True:
            now = ticks_ms()
            blinker.update(now)
            if phase == "PREPARING_AT_START":
                result, _ = gripper.update()
                if result == "READY":
                    start_leg(navigator, "START", destination)
                    phase = "DRIVING"

            elif phase == "DRIVING":
                result = navigation_step(navigator)
                if result == "ARRIVED":
                    if destination == "START":
                        print("Returned to Start; route-only" if cfg.HALL_MODE == "DISABLED"
                              else "Level 1 route completed")
                        break
                    if destination in RACK_AT_DEPOT:
                        gripper.begin_drop()
                        phase = "DROPPING"
                    else:
                        # Inside a rack the lift must stay at the approach height until pickup.
                        if not gripper.ready_for_pickup(rack_level):
                            print("Stopped at rack with incorrect pickup posture:", destination)
                            break
                        pickup = destination
                        hall_wait_started = now
                        hall_last_pole = None
                        phase = "READ_HALL"
                elif result != "MOVING":
                    print("Navigation stopped:", destination, result)
                    break

            elif phase == "READ_HALL":
                elapsed = ticks_diff(now, hall_wait_started)
                if elapsed < cfg.HALL_READ_DELAY_MS:
                    if cfg.HALL_MODE != "DISABLED":
                        # Continuously sample and print throughout the 1000 ms window.
                        # Keep using the existing 20-sample averaged Hall reading.
                        cargo_source.pickup = pickup
                        hall_last_pole = cargo_source.read_pole()
                        print("Hall reading:", pickup, elapsed, "ms", hall_last_pole)
                elif cfg.HALL_MODE == "DISABLED":
                    # Without real readings we cannot distinguish a pole from
                    # an empty slot. Visit and skip, without closing the jaw.
                    print("Visited", pickup, ": Hall not available, skipping cargo")
                    traversal.finish_slot(pickup)
                    next_destination = traversal.next_destination()
                    phase = "LEAVE_SPUR"
                else:
                    # Use the last result sampled within the window.
                    # Fall back to one read if the window passed before scanning began.
                    pole = hall_last_pole
                    if pole is None:
                        cargo_source.pickup = pickup
                        pole = cargo_source.read_pole()
                    print("Hall final:", pickup, pole)
                    if pole == "DISTRACTOR":
                        print(pickup, "neutral/distractor", "(SIMULATED)" if cfg.HALL_MODE == "SIMULATED" else "")
                        traversal.finish_slot(pickup)
                        next_destination = traversal.next_destination()
                        phase = "LEAVE_SPUR"
                    else:
                        if gripper.begin_pickup(pole, rack_level) != "GRIPPING":
                            print("Pickup posture changed:", pickup)
                            break
                        phase = "GRIPPING"

            elif phase in ("GRIPPING", "DROPPING"):
                result, pole = gripper.update()
                if result == "COMPLETE":
                    if phase == "GRIPPING":
                        red_led.value(pole == "NORTH")
                        green_led.value(pole == "SOUTH")
                        next_destination = DEPOT_FOR_POLE[pole]
                        print(pickup, pole, "->", next_destination)
                        phase = "LEAVE_SPUR"
                    else:
                        red_led.off()
                        green_led.off()
                        traversal.finish_slot(pickup, depot=destination)
                        next_destination = traversal.next_destination()
                        print("Unloaded at", destination, "->", next_destination)
                        gripper.begin_depot_exit()
                        phase = "RAISING_AT_DEPOT"

            elif phase == "RAISING_AT_DEPOT":
                result, _ = gripper.update()
                if result == "COMPLETE":
                    phase = "LEAVE_SPUR"

            elif phase == "BACKING_OUT":
                if ticks_diff(now, back_out_started) >= back_out_ms:
                    if direct_short_turn:
                        # Fixed 1500 ms reverse -> timed forward P following
                        # -> immediately rotate into the adjacent branch.
                        follow_started = now
                        phase = "FOLLOW_BEFORE_TURN"
                        print("Forward P follow", cfg.SKIPPED_RACK_FOLLOW_MS,
                              "ms at", cfg.SKIPPED_RACK_FOLLOW_SPEED_SCALE,
                              "base PWM scale before", route_for(destination, next_destination)[0])
                        # Apply the first forward PWM command immediately;
                        # do not leave the old reverse command on for 20 ms.
                        forward_follow_before_short_turn(navigator)
                    else:
                        # Cargo/depot and non-adjacent legs: unchanged.
                        start_leg(navigator, destination, next_destination)
                        destination = next_destination
                        phase = "DRIVING"
                elif direct_short_turn:
                    # Continue reverse P correction until the fixed timer ends.
                    # A junction does not end this timed manoeuvre.
                    timed_reverse_line_follow(navigator)

            elif phase == "FOLLOW_BEFORE_TURN":
                if ticks_diff(now, follow_started) >= cfg.SKIPPED_RACK_FOLLOW_MS:
                    start_leg(navigator, destination, next_destination,
                              direct_short_turn=True)
                    destination = next_destination
                    phase = "DRIVING"
                else:
                    forward_follow_before_short_turn(navigator)

            if phase == "LEAVE_SPUR":
                # Covers both a full route and the direct turn into an adjacent rack.
                if next_destination.endswith("_PICKUP") and not gripper.ready_for_pickup(rack_level):
                    print("Stopped before next rack; pickup posture is not ready:", next_destination)
                    break
                # A skipped rack moving to the *adjacent* rack already has a
                # NEXT_BRANCH route action. Reverse for a fixed 1500 ms,
                # follow forward for a short configurable time, then turn.
                # Do not run Navigator.update() here: it could consume a
                # junction action before the intended short turn.
                # Cargo deliveries, depot exits and non-adjacent legs retain
                # the original reverse-to-junction process.
                first_action = route_for(destination, next_destination)[0]
                direct_short_turn = first_action.startswith("NEXT_BRANCH_")
                if direct_short_turn:
                    navigator.left_motor.Reverse(40)
                    navigator.right_motor.Reverse(40)
                    # Start applying the existing reverse P controller now.
                    timed_reverse_line_follow(navigator)
                    back_out_ms = cfg.SKIPPED_RACK_REVERSE_MS
                    print("Timed reverse", destination, "->", next_destination,
                          back_out_ms, "ms; then forward P follow, then", first_action)
                else:
                    back_out_ms = begin_back_out(navigator, destination)
                back_out_started = ticks_ms()
                phase = "BACKING_OUT"

            sleep_ms(20)
    finally:
        try:
            navigator.stop()
            red_led.off()
            green_led.off()
        finally:
            try:
                jaw.stop()
            finally:
                lift.stop()



if __name__ == "__main__":
    main()
