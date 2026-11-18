"""Non-blocking reverse-to-junction and reverse-then-turn controller.

This preserves the original Navigator.reverse_to_junction() sequence:

1. Select the next route, stop, and start both motors in reverse.
2. Use the same LineFollower reverse correction on one- or two-white readings.
3. Count a junction only when first entering a three-/four-white region.
4. Keep reversing for STRAIGHT; otherwise stop for 100 ms and turn.
5. Finish after the existing Turner's line-capture/alignment conditions.

All timing is recorded with ticks_ms() rather than nested while/sleep loops.
The caller invokes update() once per main-loop iteration.
"""

from utime import ticks_ms, ticks_diff
import config as cfg


class ReverseController:
    """Keep the original reverse manoeuvre's locals across update calls."""

    def __init__(self, navigator):
        self.navigator = navigator
        self.next_route = None
        self.started = None
        self.on_junction = False
        self.stage = None
        self.wait_started = None
        self.pending_action = None

    def begin(self, next_route):
        """Start reversing immediately, using the existing motor commands."""
        self.navigator.set_route(next_route)
        self.next_route = next_route
        self.started = ticks_ms()
        self.navigator.left_motor.Reverse(cfg.REVERSE_LEFT_SPEED)
        self.navigator.right_motor.Reverse(cfg.REVERSE_RIGHT_SPEED)
        self.on_junction = False
        self.stage = "BACKING"
        self.wait_started = None
        self.pending_action = None
        self.navigator.mode = "REVERSING"

    def _update_turn(self):
        """Advance the same Turner used by ordinary forward navigation."""
        result = self.navigator.turner.update()
        if result == "FINISHED":
            self.navigator.mode = "FOLLOWING"
            # The reverse manoeuvre ends with a turn, not a straight crossing:
            # apply the same long cooldown as an ordinary forward turn.
            self.navigator.record_turn_end()
            return "FINISHED"
        if result == "TURN_FAILED":
            return result
        return "MOVING"

    def update(self):
        """Run one reverse step without preventing main.py from updating."""
        if self.stage == "WAIT_TURN":
            # The original code stopped for sleep_ms(100) before turning.
            if ticks_diff(ticks_ms(), self.wait_started) < 100:
                return "MOVING"
            self.navigator.turner.begin(self.pending_action)
            self.stage = "TURNING"
            return self._update_turn()

        if self.stage == "TURNING":
            # As before, the turning timeout is separate from reverse timeout.
            return self._update_turn()

        if ticks_diff(ticks_ms(), self.started) >= cfg.REVERSE_TIMEOUT_MS:
            self.navigator.stop()
            return "REVERSE_TIMEOUT"

        values = self.navigator.sensors.read()
        central_values = [0, values[1], values[2], 0]
        count = sum(values)

        if count == 0:
            # Preserve the previous motor output/correction across black gaps.
            return "MOVING"

        if count <= 2:
            self.on_junction = False
            self.navigator.follower.update(values, reverse=True)
            return "MOVING"

        # Three or four white sensors indicate a junction while reversing.
        if self.on_junction:
            self.navigator.follower.update(central_values, reverse=True)
            return "MOVING"

        self.on_junction = True
        action = self.navigator.ROUTES[self.navigator.route][self.navigator.index]
        self.navigator.index += 1
        if action == "STRAIGHT":
            self.navigator.follower.update(central_values, reverse=True)
            return "MOVING"

        self.navigator.junction_ready = False
        print(self.next_route, f"junction {self.navigator.index} -> {action} (reverse)")
        self.navigator.stop()
        self.wait_started = ticks_ms()
        self.pending_action = action
        self.stage = "WAIT_TURN"
        return "MOVING"
