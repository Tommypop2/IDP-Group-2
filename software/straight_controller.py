"""Non-blocking form of the original Navigator.straight() crossing loop.

The masking rules, steering calls, minimum crossing time, recovery timeout,
and exit-line detection are copied from the previous straight() method.
Only the local loop variables have been moved onto this controller so that
main.py can run other periodic work between crossing updates.
"""

from utime import ticks_ms, ticks_diff
import config as cfg


class StraightController:
    """Follow the centre of a junction until its original exit condition."""

    def __init__(self, navigator):
        self.navigator = navigator
        self.start = None
        self.left_branch = False
        self.right_branch = False
        self.lost_at = None
        self.crossing_ms = 0

    def begin(self, first_values):
        """Store the values formerly local to Navigator.straight()."""
        self.start = ticks_ms()
        self.left_branch = bool(first_values[0])
        self.right_branch = bool(first_values[3])
        self.lost_at = None
        self.crossing_ms = cfg.STRAIGHT_MIN_MS

    def update(self):
        """Execute one iteration of the original straight-crossing loop.

        MOVING means keep crossing; FINISHED means the line has been captured
        beyond the junction; LOST retains the original timeout behaviour.
        The sole 20 ms delay now belongs to main.py.
        """
        if ticks_diff(ticks_ms(), self.start) >= cfg.STRAIGHT_CROSS_TIMEOUT_MS:
            self.navigator.stop()
            return "LOST"

        values = self.navigator.sensors.read()
        # Once a side branch appears, suppress it for this crossing only.
        if sum(values) >= 3:
            self.left_branch = self.left_branch or bool(values[0])
            self.right_branch = self.right_branch or bool(values[3])
        main_line = values[:]
        if self.left_branch:
            main_line[0] = 0
        if self.right_branch:
            main_line[3] = 0

        if 0 < sum(main_line) <= 2:
            self.lost_at = None
            self.navigator._remember_side(main_line)
            self.navigator.follower.update(main_line)
        else:
            # Short gaps keep the original forward line-search behaviour.
            if self.lost_at is None:
                self.lost_at = ticks_ms()
            if ticks_diff(ticks_ms(), self.lost_at) >= cfg.LINE_RECOVERY_MS:
                self.navigator.stop()
                return "LOST"
            self.navigator._search()

        if (
            ticks_diff(ticks_ms(), self.start) >= self.crossing_ms
            and sum(values) <= 2
            and (values[1] or values[2])
        ):
            self.navigator.follower.update(values)
            return "FINISHED"

        return "MOVING"
