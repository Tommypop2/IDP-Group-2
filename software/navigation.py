"""Route navigation. LineFollower owns all proportional steering."""

from line_follow import LineFollower
from motor import Motor
from utime import ticks_ms, ticks_diff, sleep_ms
import config as cfg
from typing import Literal


def clamp(a, b):
    return max(-100, min(100, a)), max(-100, min(100, b))


class Navigator:
    # ROUTES = {
    #      "GO_TO_PICKUP": ("LEFT", "STRAIGHT", "STRAIGHT", "LEFT", "STOP"),
    #      "GO_TO_DEPOT": ("LEFT", "RIGHT"),
    #      "RETURN_HOME\p": ("LEFT", "STRAIGHT", "RIGHT", "STOP"),
    # }
    ROUTES = {
        "GO_TO_PICKUP": (("STOP", "0000"),),
        # "GO_TO_PICKUP": (
        #   "STRAIGHT",
        #  "LEFT",
        # "STRAIGHT",
        # "STRAIGHT",
        # "LEFT",
        # ("STOP", "0000"),
        "GO_TO_DEPOT": ("LEFT", "TIGHT_RIGHT", ("STOP", "1111")),
        "RETURN_HOME": ("LEFT", "STRAIGHT", "RIGHT", "STOP"),
    }
    mode: Literal["SEEKING", "FOLLOWING", "ARRIVED"]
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
        self.route = None
        self.mode = "SEEKING"

    def set_route(self, route):
        if route not in self.ROUTES:
            raise ValueError("Unknown route: " + route)
        self.stop()
        self.route = route
        self.index = 0
        self.mode = "SEEKING"
        self.started = ticks_ms()
        self.last_junction = self.started
        self.junction_ready = True
        self.lost_since = None
        self.last_side = 0

    def _drive(self, left, right):
        # Arc turning always drives BOTH wheels forwards. (demonstrator advice)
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

    def _remember_side(self, values):
        # Remember the last position of the white line for short recovery.
        if sum(values) == 0 or sum(values) >= 3:
            return
        left = 3 * values[0] + values[1]
        right = values[2] + 3 * values[3]
        self.last_side = -1 if left > right else (1 if right > left else 0)

    def _search(self, turning=False):
        # Straight-line recovery uses 70; only turn alignment stays at 30.
        correction = cfg.ARC_ALIGN_STEP * self.last_side
        left_base = cfg.ARC_ALIGN_LEFT_PWM if turning else cfg.BASE_SPEED
        right_base = cfg.ARC_ALIGN_RIGHT_PWM if turning else cfg.BASE_SPEED
        self._drive(left_base + correction, right_base - correction)

    def _follow_or_recover(self, values, now):
        count = sum(values)
        if 0 < count <= 2:
            self.lost_since = None
            self._remember_side(values)
            self.follower.update(values)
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
        self._search()
        return "MOVING"

    def turn(self, direction):
        """Make a normal arc or a tight turn, then align to the new white line."""
        if direction not in ("LEFT", "RIGHT", "TIGHT_LEFT", "TIGHT_RIGHT"):
            raise ValueError("Unknown turn direction: " + direction)
        
        tight = direction.startswith("TIGHT_")
        side = "LEFT" if direction.endswith("LEFT") else "RIGHT"

        start = ticks_ms()
        departed = False
        aligning = False
        centered_at = None
        if tight:
            self.left_motor.Forward(80)
            self.right_motor.Forward(80)
            sleep_ms(900)
            arc_speeds = (-80, 50) if side == "LEFT" else (50, -80)
        else:
            arc_speeds = cfg.ARC_LEFT_DRIVE if side == "LEFT" else cfg.ARC_RIGHT_DRIVE
        departure = ("0000", "1000") if side == "LEFT" else ("0000", "0001")
        capture = (
            ("1100", "0100", "0110", "0010")
            if side == "LEFT"
            else ("0011", "0010", "0110", "0100")
        )
        print("TURN", direction)

        while ticks_diff(ticks_ms(), start) < cfg.ARC_TIMEOUT_MS:
            values = self.sensors.read()
            bits = "".join(str(v) for v in values)
            elapsed = ticks_diff(ticks_ms(), start)

            if not aligning:
                self._drive(*arc_speeds)
                if bits in departure:
                    departed = True
                if departed and elapsed >= cfg.ARC_MIN_MS and bits in capture:
                    aligning = True
                    print("TURN line_captured", bits)
                    # self.follower.update(values)
                    # return "MOVING"
            else:
                # Low-speed proportional alignment; never turn a motor backwards.
                self._remember_side(values)
                self._search(turning=True)
                if bits == "0110" or bits == "1111":
                    self.follower.update(values)
                    return "MOVING"
                    if centered_at is None:
                        centered_at = ticks_ms()
                    if ticks_diff(ticks_ms(), centered_at) >= cfg.ARC_ALIGN_MS:
                        self.follower.update(values)
                        return "MOVING"
                else:
                    centered_at = None
            sleep_ms(20)
        print("TURN timeout", direction, bits, elapsed)
        self.stop()
        return "TURN_FAILED"

    def straight(self, first_values):
        """Cross a T/crossroad using LineFollower, ignoring side branches."""
        start = ticks_ms()
        left_branch = bool(first_values[0])
        right_branch = bool(first_values[3])
        lost_at = None
        crossing_ms = cfg.JUNCTION_CENTER_MS + cfg.STRAIGHT_MIN_MS

        while ticks_diff(ticks_ms(), start) < cfg.STRAIGHT_CROSS_TIMEOUT_MS:
            values = self.sensors.read()
            # Once a side branch is observed, mask it for this crossing only.
            if sum(values) >= 3:
                left_branch = left_branch or bool(values[0])
                right_branch = right_branch or bool(values[3])
            main_line = values[:]
            if left_branch:
                main_line[0] = 0
            if right_branch:
                main_line[3] = 0

            if 0 < sum(main_line) <= 2:
                lost_at = None
                self._remember_side(main_line)
                self.follower.update(main_line)  # Reuse the original P controller.
            else:
                # A brief blank patch is not an immediate LOST.
                if lost_at is None:
                    lost_at = ticks_ms()
                if ticks_diff(ticks_ms(), lost_at) >= cfg.LINE_RECOVERY_MS:
                    self.stop()
                    return "LOST"
                self._search()

            if (
                ticks_diff(ticks_ms(), start) >= crossing_ms
                and sum(values) <= 2
                and (values[1] or values[2])
            ):
                self.follower.update(values)
                return "MOVING"
            sleep_ms(20)

        self.stop()
        return "LOST"

    def reverse_to_junction(self, next_route):
        """Reverse with the SAME LineFollower until all four sensors see white."""
        self.set_route(next_route)
        start = ticks_ms()
        self.left_motor.Reverse(cfg.REVERSE_LEFT_SPEED)
        self.right_motor.Reverse(cfg.REVERSE_RIGHT_SPEED)
        # Flag so we only count each junction once
        on_junction = False
        while ticks_diff(ticks_ms(), start) < cfg.REVERSE_TIMEOUT_MS:
            values = self.sensors.read()
            central_values = [0, values[1], values[2], 0]
            count = sum(values)
            if count == 0:
                # Keep last correction
                sleep_ms(20)
                continue
            if count <= 2:
                # On the line so use proportional control
                on_junction = False
                self.follower.update(values, reverse=True)
                sleep_ms(20)
                continue

            # At a junction (>=3 white sensors)
            # If action is straight
            # self.stop()
            if on_junction:
                # Already counted this junction, so keep following the line.
                self.follower.update(central_values, reverse=True)
                sleep_ms(20)
                continue
            # This is a new junction, so count it and act accordingly
            on_junction = True
            action = self.ROUTES[self.route][self.index]  # type: ignore
            self.index += 1
            if action == "STRAIGHT":
                # Continue with proportional control
                # Mask values to centre two
                self.follower.update(central_values, reverse=True)
                sleep_ms(20)
                continue
            # Otherwise we're turning, so execute the turn function
            self.junction_ready = False
            print(next_route, f"junction {self.index} -> {action} (reverse)")
            self.stop()
            sleep_ms(100)
            result = self.turn(action)
            if result == "MOVING":
                self.mode = "FOLLOWING"
                self.last_junction = ticks_ms()
            return result

        self.stop()
        return "REVERSE_TIMEOUT"

    def update(self):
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

        # React to one junction only once; rearm on an ordinary line later.
        if not self.junction_ready and 0 < count <= 2:
            if ticks_diff(now, self.last_junction) >= cfg.JUNCTION_COOLDOWN_MS:
                self.junction_ready = True

        actions = self.ROUTES[self.route]  # type: ignore
        action = actions[self.index]
        # action_ahead = actions[self.index + 1] if self.index + 1 < len(actions) else None
        print(actions, self.index, action, values, count, self.junction_ready)
        # Check for STOP action
        if isinstance(action, tuple) and action[0] == "STOP":
            if "".join(str(v) for v in values) == action[1]:
                self.stop()
                self.mode = "ARRIVED"
                return "ARRIVED"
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
                    result = self.straight(values)
                # elif action == "REVERSE":
                #     if self.route == "GO_TO_DEPOT":
                #         # Depot is identified by the route's junction, NOT by 0000.
                #         self.stop()
                #         print("At Loading Area 4: simulated unloading")
                #         sleep_ms(cfg.UNLOAD_PAUSE_MS)
                #     result = self._reverse_until_junction(skip_current=True)
                #     if result == "MOVING":
                #         if self.route == "GO_TO_DEPOT" and self.index == len(actions):
                #             self.mode = "ARRIVED"
                #             return "ARRIVED"
                #         # Let the next route instruction handle this new junction.
                #         self.junction_ready = True
                else:
                    result = self.turn(action)
                self.last_junction = ticks_ms()
                self.lost_since = None
                return result
            self._drive(cfg.BASE_SPEED, cfg.BASE_SPEED)
            return "MOVING"

        return self._follow_or_recover(values, now)
