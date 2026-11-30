"""Reverse-only motion primitives for the new one-move Controller.

The Navigator owns the destination and provides its stop predicate. This
module never advances route indices or starts another turn automatically.
"""

from utime import ticks_ms, ticks_diff
import config as cfg


class ReverseController:
    def __init__(self, controller):
        self.controller = controller
        self.phase = "IDLE"
        self.started = None
        self.clearance_ms = 0
        self.reverse_started = None
        self.duration_ms = None
        self.regular_line_seen = False

    def begin_to_condition(self, clearance_ms=800):
        """Back away from the spur before tracking the line in reverse.

        The caller may select 1500 ms for a depot exit; the Navigator's
        next_move result does not encode which kind of spur was departed.
        """
        self.started = ticks_ms()
        self.clearance_ms = clearance_ms
        self.reverse_started = None
        self.regular_line_seen = False
        self.duration_ms = None
        self.phase = "CLEARANCE"
        self.controller._drive(-cfg.REVERSE_LEFT_SPEED,
                               -cfg.REVERSE_RIGHT_SPEED)

    def begin_timed(self, duration_ms):
        """Timed reverse used as the first phase of a rack-to-rack move."""
        self.started = ticks_ms()
        self.duration_ms = duration_ms
        self.regular_line_seen = False
        self.phase = "TIMED"
        self.controller._drive(-cfg.REVERSE_LEFT_SPEED,
                               -cfg.REVERSE_RIGHT_SPEED)

    def update(self, stop_condition=None):
        now = ticks_ms()
        if self.phase == "TIMED":
            if ticks_diff(now, self.started) >= self.duration_ms:
                self.phase = "FINISHED"
                return "FINISHED"
            self._reverse_follow()
            return "MOVING"

        if self.phase == "CLEARANCE":
            if ticks_diff(now, self.started) < self.clearance_ms:
                return "MOVING"
            self.reverse_started = now
            self.phase = "TRACKING"
            self.controller._drive(-cfg.REVERSE_LEFT_SPEED,
                                   -cfg.REVERSE_RIGHT_SPEED)
            return "MOVING"

        if self.phase == "TRACKING":
            if ticks_diff(now, self.reverse_started) >= cfg.REVERSE_TIMEOUT_MS:
                self.controller.stop()
                self.phase = "FAILED"
                return "REVERSE_TIMEOUT"
            values = self.controller.sensors.read()
            count = sum(values)
            if 0 < count <= 2 and not stop_condition(values):
                self.regular_line_seen = True
            # Avoid falsely confirming the starting spur before the robot has
            # reversed over at least one ordinary section of white line.
            if self.regular_line_seen and stop_condition(values):
                self.controller.stop()
                self.phase = "FINISHED"
                return "FINISHED"
            if count == 0:
                return "MOVING"  # Hold the previous reverse motor command.
            if count >= 3:
                values = [0, values[1], values[2], 0]
            self.controller.follower.update(values, reverse=True)
            return "MOVING"
        raise ValueError("ReverseController.update in invalid phase " + str(self.phase))

    def _reverse_follow(self):
        values = self.controller.sensors.read()
        count = sum(values)
        if count == 0:
            return
        if count >= 3:
            values = [0, values[1], values[2], 0]
        self.controller.follower.update(
            values, reverse=True, reverse_overshoot=False
        )
