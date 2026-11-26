"""Level 1 mission with dynamic routes and the original simple reverse controller.

Only the main control loop is continuously running. Hall readings are optional:
with HALL_MODE=DISABLED the robot visits all slots but DOES NOT classify cargo.
"""

from machine import ADC, Pin
from utime import sleep_ms, ticks_diff, ticks_ms

import config as cfg
from gripper import Gripper
from led import LEDBlinker
from line_follow import LineFollower
from motor import Motor, ServoMotor
from navigation import Navigator
from reset_handler import ResetHandler
from routes import DEPOT_FOR_POLE, RACK_AT_DEPOT, LevelOneTraversal, route_for
from sensors import GripperSensors, LineSensors


class CargoPoleSource:
    """Optional Hall input: real ADC, explicitly simulated readings, or disabled."""

    def __init__(self):
        self.pickup = None
        self.actual = None
        if cfg.HALL_MODE == "REAL":
            # This uses the uploaded GripperSensors implementation; ranging is
            # not needed for the Level 1 no-distance-sensor strategy.
            self.actual = GripperSensors(None, None, ADC(Pin(cfg.HALL_ADC_PIN)))

    def read_pole(self):
        if cfg.HALL_MODE == "REAL":
            return self.actual.read_pole()
        if cfg.HALL_MODE == "SIMULATED":
            rack = self.pickup[:-7] if self.pickup and self.pickup.endswith("_PICKUP") else self.pickup
            result = cfg.SIMULATED_HALL_RESULTS.get(rack, "DISTRACTOR")
            if result not in ("NORTH", "SOUTH", "DISTRACTOR"):
                raise ValueError("Invalid simulated Hall result: " + str(result))
            print("SIMULATED Hall", rack, "->", result)
            return result
        # This should not normally be called in DISABLED mode; main skips the
        # pickup instead of interpreting an unavailable sensor as real data.
        return "DISTRACTOR"


def make_navigator():
    """Create navigation using the uploaded P-controller and reverse logic."""
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)
    sensors = LineSensors(cfg.IR_PINS)
    return Navigator(sensors, LineFollower(sensors, left_motor, right_motor))


def begin_back_out(navigator, origin):
    """Keep the existing 800/1500 ms departure movements before line reverse."""
    navigator.left_motor.Reverse(40)
    if origin in RACK_AT_DEPOT:
        navigator.right_motor.Reverse(50)
        return 1500
    navigator.right_motor.Reverse(40)
    return 800


def start_leg(navigator, origin, destination, direct_short_turn=False):
    """Install a route; adjacent skipped racks can start turning without a junction search."""
    actions = route_for(origin, destination)
    navigator.ROUTES = {destination: actions}
    print("Route", origin, "->", destination, actions)
    if origin == "START" or direct_short_turn:
        # After the timed 1500 ms rack reverse and short forward P-follow,
        # the adjacent turn rotates immediately. Reverse-to-junction uses the
        # original 900 ms forward approach.
        navigator.set_route(destination)
        navigator.index = 1
        navigator.junction_ready = False
        navigator.turn(actions[0], skip_forward_approach=direct_short_turn)
    else:
        # The uploaded ReverseController consumes route action 0 at the first
        # 3+/4-white junction and runs the same Turner after a 100 ms pause.
        navigator.reverse_to_junction(destination)


def forward_follow_before_short_turn(navigator):
    """Follow the line after timed reverse, without consuming junction actions.

    During this short timed phase the normal P controller handles 1-2 white
    sensors. A wide junction is driven through without invoking Navigator's
    route handler; on 0000 use the existing brief line-search correction.
    """
    values = navigator.sensors.read()
    count = sum(values)
    if 0 < count <= 2:
        navigator._remember_side(values)
        navigator.follower.update(values)
    elif count >= 3:
        navigator._drive(cfg.BASE_LEFT_SPEED, cfg.BASE_RIGHT_SPEED)
    else:
        navigator._search()


def navigation_step(navigator):
    """Dispatch exactly one controller tick, without a nested motion loop."""
    if navigator.mode == "REVERSING":
        result = navigator.reverser.update()
        return "MOVING" if result == "FINISHED" else result

    if navigator.mode in ("TURNING", "ALIGNING"):
        result = navigator.turner.update()
        if result == "FINISHED":
            navigator.mode = "FOLLOWING"
            navigator.record_turn_end()
        elif result == "ALIGNING":
            navigator.mode = "ALIGNING"
        elif result == "TURN_FAILED":
            navigator.record_turn_end()
            return result
        return "MOVING"

    if navigator.mode == "CROSSING":
        result = navigator.crossing.update()
        if result == "FINISHED":
            navigator.mode = "FOLLOWING"
            navigator.record_straight_end()
            return "MOVING"
        return result

    return navigator.update()


def validate_hall_mode():
    """Do not use unknown ADC thresholds or silently fabricate Hall results."""
    if cfg.HALL_MODE not in ("DISABLED", "SIMULATED", "REAL"):
        raise ValueError("Invalid HALL_MODE: " + str(cfg.HALL_MODE))
    if cfg.HALL_MODE == "REAL":
        if cfg.HALL_NORTH_MIN is None or cfg.HALL_SOUTH_MAX is None:
            raise ValueError("Calibrate both Hall thresholds before REAL mode")
        if cfg.HALL_SOUTH_MAX >= cfg.HALL_NORTH_MIN:
            raise ValueError("Hall SOUTH threshold must be below NORTH threshold")


def main():
    validate_hall_mode()
    red_led = Pin(cfg.CARGO_RED_LED_PIN, Pin.OUT, value=0)
    if ResetHandler().in_reset_state():
        # Abort safely instead of entering a second endless waiting loop.
        red_led.on()
        print("Reset hold active; no motors started")
        return

    navigator = make_navigator()
    gripper_motor = ServoMotor(jaw_pin=cfg.JAW_SERVO_PIN)
    cargo_source = CargoPoleSource()
    gripper = Gripper(gripper_motor, cargo_source)
    green_led = Pin(cfg.CARGO_GREEN_LED_PIN, Pin.OUT, value=0)
    blinker = LEDBlinker(Pin(14, Pin.OUT), 1)

    traversal = LevelOneTraversal()
    destination = traversal.next_destination()
    phase = "DRIVING"
    pickup = None
    next_destination = None
    back_out_started = None
    back_out_ms = None
    follow_started = None
    direct_short_turn = False

    print("Level 1 HALL_MODE:", cfg.HALL_MODE)
    if cfg.HALL_MODE == "DISABLED":
        print("ROUTE-ONLY MODE: slots visited, NOT Hall-checked; jaw stays open")

    try:
        gripper.begin_open()
        opening_at_start = True
        start_leg(navigator, "START", destination)

        while True:
            now = ticks_ms()
            blinker.update(now)
            if opening_at_start:
                result, _ = gripper.update()
                opening_at_start = result != "COMPLETE"

            if phase == "DRIVING":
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
                        pickup = destination
                        phase = "READ_HALL"
                elif result != "MOVING":
                    print("Navigation stopped:", destination, result)
                    break

            elif phase == "READ_HALL" and not opening_at_start:
                if cfg.HALL_MODE == "DISABLED":
                    # Without real readings we cannot distinguish a pole from
                    # an empty slot. Visit and skip, without closing the jaw.
                    print("Visited", pickup, ": Hall not available, skipping cargo")
                    traversal.finish_slot(pickup)
                    next_destination = traversal.next_destination()
                    phase = "LEAVE_SPUR"
                else:
                    cargo_source.pickup = pickup
                    if gripper.begin_pickup() == "DISTRACTOR":
                        print(pickup, "neutral/distractor", "(SIMULATED)" if cfg.HALL_MODE == "SIMULATED" else "")
                        traversal.finish_slot(pickup)
                        next_destination = traversal.next_destination()
                        phase = "LEAVE_SPUR"
                    else:
                        red_led.value(gripper.cargo_pole == "NORTH")
                        green_led.value(gripper.cargo_pole == "SOUTH")
                        phase = "GRIPPING"

            elif phase in ("GRIPPING", "DROPPING"):
                result, pole = gripper.update()
                if result == "COMPLETE":
                    if phase == "GRIPPING":
                        next_destination = DEPOT_FOR_POLE[pole]
                        print(pickup, pole, "->", next_destination)
                    else:
                        red_led.off()
                        green_led.off()
                        traversal.finish_slot(pickup, depot=destination)
                        next_destination = traversal.next_destination()
                        print("Unloaded at", destination, "->", next_destination)
                    phase = "LEAVE_SPUR"

            elif phase == "BACKING_OUT":
                if ticks_diff(now, back_out_started) >= back_out_ms:
                    if direct_short_turn:
                        # Fixed 1500 ms reverse -> timed forward P following
                        # -> immediately rotate into the adjacent branch.
                        follow_started = now
                        phase = "FOLLOW_BEFORE_TURN"
                        print("Forward P follow", cfg.SKIPPED_RACK_FOLLOW_MS,
                              "ms before", route_for(destination, next_destination)[0])
                        # Apply the first forward PWM command immediately;
                        # do not leave the old reverse command on for 20 ms.
                        forward_follow_before_short_turn(navigator)
                    else:
                        # Cargo/depot and non-adjacent legs: unchanged.
                        start_leg(navigator, destination, next_destination)
                        destination = next_destination
                        phase = "DRIVING"

            elif phase == "FOLLOW_BEFORE_TURN":
                if ticks_diff(now, follow_started) >= cfg.SKIPPED_RACK_FOLLOW_MS:
                    start_leg(navigator, destination, next_destination,
                              direct_short_turn=True)
                    destination = next_destination
                    phase = "DRIVING"
                else:
                    forward_follow_before_short_turn(navigator)

            if phase == "LEAVE_SPUR":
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
            gripper_motor.stop_jaw()


if __name__ == "__main__":
    main()
