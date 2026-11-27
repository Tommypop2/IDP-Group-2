"""Mission-level navigation helpers used by main.py.

Low-level controllers remain in navigation.py, turner.py, and line_follow.py.
"""

import config as cfg
from line_follow import LineFollower
from motor import Motor
from Controller import Controller
from routes import RACK_AT_DEPOT, route_for
from sensors import LineSensors


def make_navigator():
    """Create navigation using the uploaded P-controller and reverse logic."""
    left_motor = Motor(cfg.LEFT_DIR, cfg.LEFT_PWM)
    right_motor = Motor(cfg.RIGHT_DIR, cfg.RIGHT_PWM)
    sensors = LineSensors(cfg.IR_PINS)
    return Controller(sensors, LineFollower(sensors, left_motor, right_motor))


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
    sensors with its original Kp; only the base PWM is lower. A wide junction
    is driven through without invoking Navigator's
    route handler; on 0000 use the existing brief line-search correction.
    """
    values = navigator.sensors.read()
    count = sum(values)
    scale = cfg.SKIPPED_RACK_FOLLOW_SPEED_SCALE
    if 0 < count <= 2:
        navigator._remember_side(values)
        navigator.follower.update(values, forward_speed_scale=scale)
    elif count >= 3:
        navigator._drive(cfg.BASE_LEFT_SPEED * scale,
                         cfg.BASE_RIGHT_SPEED * scale)
    else:
        navigator._search(speed_scale=scale)


def timed_reverse_line_follow(navigator):
    """Apply the existing reverse P controller during a timed rack back-out.

    This helper does not detect, count, or act on junctions. The mission timer
    in main.py is the only condition that ends this reverse movement.
    """
    values = navigator.sensors.read()
    count = sum(values)

    if count == 0:
        # Same as ReverseController: hold the previous reverse motor output
        # across a temporary all-black gap instead of stopping.
        return

    if count >= 3:
        # Same as ReverseController when crossing a junction: ignore its
        # outer IR sensors so the existing reverse P control can continue.
        values = [0, values[1], values[2], 0]

    navigator.follower.update(values, reverse=True, reverse_overshoot=False)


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
