"""Route navigation. LineFollower owns all proportional steering."""

from line_follow import LineFollower
from motor import Motor
from turner import Turner
from straight_controller import StraightController
from reverse_controller import ReverseController
from utime import ticks_ms, ticks_diff
import config as cfg
from typing import Literal


def clamp(a, b):
    return max(-100, min(100, a)), max(-100, min(100, b))


class Controller:
    ROUTES = {
        #"GO_TO_PICKUP": ("STRAIGHT","STRAIGHT","LEFT",("STOP", "0000"),),
        "GO_TO_PICKUP": (
            "STRAIGHT", "LEFT", "STRAIGHT", "STRAIGHT",
            "STRAIGHT", "STRAIGHT", "STRAIGHT", "LEFT", ("STOP", "0000"),
        ),
        "GO_TO_DEPOT": (
            "TIGHT_RIGHT", "STRAIGHT", "STRAIGHT",  "TIGHT_RIGHT", ("STOP", "1111"),
        ),
        "RETURN_HOME": ("LEFT", "STRAIGHT", "RIGHT", "STOP"),
    }
    # Navigation phases: SEEKING and ARRIVED already existed; TURNING and
    # ALIGNING expose the two stages of the original blocking turn routine.
    mode: Literal[
        "SEEKING", "FOLLOWING", "TURNING", "ALIGNING",
        "CROSSING", "REVERSING", "ARRIVED",
    ]
    index: int
    """Index of the next action in the current route"""
    left_motor: Motor
    right_motor: Motor
    has_turned_right = False

    def __init__(self, sensors, follower):
        self.sensors = sensors
        self.follower: LineFollower = follower
        self.left_motor: Motor = follower.left_motor
        self.right_motor: Motor = follower.right_motor
        # Turner stores the arc/alignment loop variables between update calls.
        # LineFollower still owns proportional steering; route choices stay here.
        self.turner = Turner(self)
        self.crossing = StraightController(self)
        self.reverser = ReverseController(self)
        self.route = None
        self.mode = "SEEKING"
        # Only the end of an adjacent NEXT_BRANCH spur needs STOP protection.
        self.branch_stop_guard = False
        self.branch_line_seen = False
        self.branch_black_since = None

    def set_route(self, route):
        if route not in self.ROUTES:
            raise ValueError("Unknown route: " + route)
        self.stop()
        self.route = route
        self.index = 0
        self.mode = "SEEKING"
        self.started = ticks_ms()
        self.junction_ready = True
        self.lost_since = None
        self.last_side = 0
        self.branch_stop_guard = False
        self.branch_line_seen = False
        self.branch_black_since = None

    def _drive(self, left, right):
        # Signed PWM commands: positive drives forward; negative drives reverse.
        # This supports both normal arcs and the existing tight-turn wheel pairs.
        left, right = clamp(left, right)
        if left > 0:
            self.left_motor.Forward(left)
        else:
            self.left_motor.Reverse(-left)
        if right > 0:
            self.right_motor.Forward(right)
        else:
            self.right_motor.Reverse(-right)

    def stop(self):
        self.follower.stop()

    def record_turn_end(self):
        """Require a fresh line sighting before accepting NEXT_BRANCH STOP 0000."""
        self.lost_since = None
        actions = self.ROUTES.get(self.route, ())
        next_action = actions[self.index] if self.index < len(actions) else None
        self.branch_stop_guard = (
            self.turner.direction in ("NEXT_BRANCH_LEFT", "NEXT_BRANCH_RIGHT")
            and next_action == ("STOP", "0000")
        )
        self.branch_line_seen = False
        self.branch_black_since = None

    def record_straight_end(self):
        """Clear the recovery timer when a straight crossing finishes."""
        self.record_turn_end()

    def _remember_side(self, values):
        # Remember the last position of the white line for short recovery.
        if sum(values) == 0 or sum(values) >= 3:
            return
        left = 3 * values[0] + values[1]
        right = values[2] + 3 * values[3]
        self.last_side = -1 if left > right else (1 if right > left else 0)

    def _search(self, turning=False, speed_scale=1.0):
        # The timed post-reverse recovery can lower base PWM, but does not
        # change ARC_ALIGN_STEP or the left/right steering correction.
        correction = cfg.ARC_ALIGN_STEP * self.last_side
        left_base = cfg.ARC_ALIGN_LEFT_PWM if turning else cfg.BASE_SPEED
        right_base = cfg.ARC_ALIGN_RIGHT_PWM if turning else cfg.BASE_SPEED
        self._drive(left_base * speed_scale + correction,
                    right_base * speed_scale - correction)

    def _follow_or_recover(self, values, now, forward_speed_scale=1.0):
        count = sum(values)
        if 0 < count <= 2:
            self.lost_since = None
            self._remember_side(values)
            self.follower.update(values, forward_speed_scale=forward_speed_scale)
            return "MOVING"

        if self.lost_since is None:
            self.lost_since = now
        if ticks_diff(now, self.lost_since) >= cfg.LINE_RECOVERY_MS:
            self.stop()
            # A blank spur after the last instruction marks pickup/dropoff.
            if (
                count == 0
                and self.index == len(self.ROUTES[self.route])  # type: ignore
                and self.route != "RETURN_HOME"
            ):  # type: ignore
                self.mode = "ARRIVED"
                return "ARRIVED"
            print("NAV line_search_timeout", values)
            return "LOST"
        self._search(speed_scale=forward_speed_scale)
        return "MOVING"

    def turn(self, direction, skip_forward_approach=False):
        """Start the original turn; main.py calls Turner.update() each tick.

        Both regular and tight turn speeds, pre-drive, departure/capture IR
        patterns and alignment are still implemented by Turner unchanged.
        """
        self.turner.begin(direction, skip_forward_approach=skip_forward_approach)
        self.mode = "TURNING"
        return "MOVING"

    def straight(self, first_values):
        """Begin the unchanged straight-crossing algorithm without waiting."""
        self.crossing.begin(first_values)
        self.mode = "CROSSING"
        return "MOVING"

    def reverse_to_junction(self, next_route):
        """Start reverse navigation; ReverseController.update() does the work.

        This intentionally returns before reaching the junction. The caller
        checks for FINISHED in subsequent updates instead of waiting here.
        """
        self.reverser.begin(next_route)
        # The original blocking method took its first IR sample immediately.
        return self.reverser.update()

    def update(self):
        """Handle seeking, line following and route decisions for one tick.

        main.py dispatches TURNING/ALIGNING, CROSSING, and REVERSING to their
        controllers. Navigator keeps the original route indexing, junction
        detection, line recovery, and action selection without nested loops.
        """
        if self.mode == "ARRIVED":
            self.stop()
            return "ARRIVED"

        values = self.sensors.read()
        count = sum(values)
        now = ticks_ms()

        if self.mode == "SEEKING":
            if 0 < count <= 2:
                self.mode = "FOLLOWING"
                self.junction_ready = True
            elif ticks_diff(now, self.started) >= cfg.SEARCH_TIMEOUT_MS:
                self.stop()
                return "LOST"
            else:
                self._drive(cfg.BASE_SPEED, cfg.BASE_SPEED)
                return "MOVING"

        actions = self.ROUTES[self.route]  # type: ignore
        action = actions[self.index]

        # Re-arm junction detection after the sensors return to an ordinary
        # one- or two-white line. No time-based junction cooldown is applied.
        if not self.junction_ready and 0 < count <= 2:
            self.junction_ready = True

        # action_ahead = actions[self.index + 1] if self.index + 1 < len(actions) else None
        print(actions, self.index, action, values, count, self.junction_ready)
        # STOP 0000 on an adjacent spur: avoid reacting to a transient loss
        # immediately after the short turn. No extra white-line timer or
        # minimum post-turn wait is required.
        if isinstance(action, tuple) and action[0] == "STOP":
            # Only a rack pickup spur ends in STOP 0000. Slow its forward
            # base PWM without changing the line-follower error or Kp.
            branch_speed_scale = (
                cfg.BRANCH_FORWARD_SPEED / cfg.BASE_SPEED
                if action == ("STOP", "0000") else 1.0
            )
            bits = "".join(str(v) for v in values)
            if action == ("STOP", "0000") and self.branch_stop_guard:
                if 0 < count <= 2:
                    # One ordinary line sighting AFTER the turn is sufficient.
                    self.branch_line_seen = True
                    self.branch_black_since = None
                elif count == 0:
                    if self.branch_line_seen:
                        if self.branch_black_since is None:
                            self.branch_black_since = now
                        elif ticks_diff(now, self.branch_black_since) >= cfg.NEXT_BRANCH_STOP_BLACK_MS:
                            self.stop()
                            self.mode = "ARRIVED"
                            print("NEXT_BRANCH end confirmed")
                            return "ARRIVED"
                    # Too early, or not black long enough: attempt line recovery.
                    return self._follow_or_recover(
                        values, now, forward_speed_scale=branch_speed_scale
                    )
                else:
                    self.branch_black_since = None
            elif bits == action[1]:
                self.stop()
                self.mode = "ARRIVED"
                return "ARRIVED"
            if count >= 3:
                self._drive(cfg.BASE_SPEED * branch_speed_scale,
                            cfg.BASE_SPEED * branch_speed_scale)
                return "MOVING"
            return self._follow_or_recover(
                values, now, forward_speed_scale=branch_speed_scale
            )
        if count >= 3:
            if self.junction_ready:
                if self.index >= len(actions):
                    self.stop()
                    return "UNEXPECTED_JUNCTION"
                self.index += 1
                self.junction_ready = False
                print(self.route, f"junction {self.index} -> {action}")
                if action == "STOP":
                    self.stop()
                    self.mode = "ARRIVED"
                    return "ARRIVED"
                if action == "STRAIGHT":
                    # The crossing controller applies the same side-branch
                    # masks and minimum crossing duration. Run its first step
                    # now, as the original straight() loop did immediately.
                    self.straight(values)
                    return self.crossing.update()
                # Regular and tight turns are both started here. Turner picks
                # their different wheel-speed ratios without changing them.
                self.turn(action)
                self.lost_since = None
                return "MOVING"
            self._drive(cfg.BASE_SPEED, cfg.BASE_SPEED)
            return "MOVING"

        return self._follow_or_recover(values, now)
