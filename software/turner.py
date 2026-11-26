"""Step-by-step turning controller used by the navigation state machine.

The original turning routine performed the whole manoeuvre inside one blocking
loop. This class retains the same motor commands, IR patterns, timings and
completion conditions, but stores the loop variables between ``update()`` calls.

``TURNING`` and ``ALIGNING`` are the two phases exposed to ``Navigator``.
Line-following corrections during alignment still belong to ``LineFollower``
and the existing navigation recovery helpers.
"""

from utime import ticks_ms, ticks_diff
import config as cfg


class Turner:
    """Execute one left/right turn across repeated navigation updates.

    A ``Navigator`` provides the existing sensors, motors and alignment helpers.
    The controller does not own route decisions or add new mission states.
    """

    def __init__(self, navigator):
        self.navigator = navigator
        self.direction = None
        self.side = None
        self.started = None
        self.arc_started = None
        self.departed = False
        self.aligning = False
        self.centered_at = None
        self.arc_speeds = None
        self.departure = ()
        self.capture = ()
        self.last_bits = ""
        self.last_elapsed = 0
        self.pre_driving = False

    def begin(self, direction, skip_forward_approach=False):
        """Select the existing arc parameters and initialise one turn.

        LEFT/RIGHT and NEXT_BRANCH_LEFT/RIGHT use independent forward-arc speeds.
        NEXT_BRANCH turns skip the 900 ms approach only when requested by
        the timed adjacent-rack route; their capture and alignment logic is
        otherwise unchanged. TIGHT and RACK_270 keep their original signed
        wheel-speed pairs and approach.
        A negative speed is handled as reverse by ``Navigator._drive``.

        The overall timeout starts before the tight-turn approach, matching
        the original implementation. The tight arc's minimum capture timer
        starts after that approach, so the 900 ms does not count toward it.
        """
        if direction not in (
            "LEFT", "RIGHT", "TIGHT_LEFT", "TIGHT_RIGHT",
            "NEXT_BRANCH_LEFT", "NEXT_BRANCH_RIGHT",
            "RACK_270_LEFT", "RACK_270_RIGHT",
        ):
            raise ValueError("Unknown turn direction: " + direction)

        # Keep the established approach and timing gates for non-regular turns.
        # NEXT_BRANCH uses a forward arc motor command, but still uses its
        # existing min-capture timer and the same departure/capture conditions.
        tight = direction not in ("LEFT", "RIGHT")
        self.direction = direction
        self.side = "LEFT" if direction.endswith("LEFT") else "RIGHT"
        self.started = ticks_ms()
        self.arc_started = None if tight and not skip_forward_approach else self.started
        self.departed = False
        self.aligning = False
        self.centered_at = None
        self.last_bits = ""
        self.last_elapsed = 0
        self.pre_driving = tight and not skip_forward_approach

        if tight:
            if direction.startswith("NEXT_BRANCH_"):
                # Adjacent branch: forward arc (both wheels forward), not pivot.
                # Do not change the existing NEXT_BRANCH capture/align logic.
                self.arc_speeds = (
                    cfg.NEXT_BRANCH_ARC_LEFT_DRIVE if self.side == "LEFT"
                    else cfg.NEXT_BRANCH_ARC_RIGHT_DRIVE
                )
            else:
                self.arc_speeds = (-80, 50) if self.side == "LEFT" else (50, -80)
            if self.pre_driving:
                self.navigator.left_motor.Forward(80)
                self.navigator.right_motor.Forward(80)
            else:
                # Start the selected arc immediately after the timed follow;
                # skip the 900 ms forward approach without changing the gate.
                self.navigator._drive(*self.arc_speeds)
        else:
            self.arc_speeds = (
                cfg.ARC_LEFT_DRIVE if self.side == "LEFT" else cfg.ARC_RIGHT_DRIVE
            )

        # ``departure`` means the robot has observed a pattern indicating that
        # it has started leaving the original junction. ``capture`` represents
        # possible sightings of the new branch. Both sets are unchanged from
        # the previous Navigator.turn implementation.
        self.departure = (
            ("0000", "1000") if self.side == "LEFT" else ("0000", "0001")
        )
        self.capture = (
            ("1100", "0100", "0110", "0010")
            if self.side == "LEFT"
            else ("0011", "0010", "0110", "0100")
        )
        if not tight:
            print("TURN", direction)

    def update(self):
        """Advance one control-loop step.

        Returns TURNING while searching for the new branch, ALIGNING after
        capture, FINISHED once the central sensors see the line, or TURN_FAILED
        if the unchanged turn timeout expires. The surrounding loop supplies
        the original 20 ms cadence instead of sleeping inside this method.
        """
        if ticks_diff(ticks_ms(), self.started) >= cfg.ARC_TIMEOUT_MS:
            print("TURN timeout", self.direction, self.last_bits, self.last_elapsed)
            self.navigator.stop()
            return "TURN_FAILED"

        if self.pre_driving:
            # Keep both motors at Forward(80) for the original 900 ms. No IR
            # readings or arc commands occurred during the old sleep either.
            if ticks_diff(ticks_ms(), self.started) < 900:
                return "TURNING"
            self.pre_driving = False
            self.arc_started = ticks_ms()
            print("TURN", self.direction)

        values = self.navigator.sensors.read()
        bits = "".join(str(v) for v in values)
        elapsed = ticks_diff(ticks_ms(), self.started)
        self.last_bits = bits
        self.last_elapsed = elapsed

        if not self.aligning:
            # Keep turning until both the departure and branch-capture
            # conditions have been seen, after the relevant minimum arc time.
            self.navigator._drive(*self.arc_speeds)
            if bits in self.departure:
                self.departed = True
            arc_elapsed = ticks_diff(ticks_ms(), self.arc_started)
            min_arc_ms = (
                cfg.TIGHT_ARC_MIN_MS
                if self.direction not in ("LEFT", "RIGHT")
                else cfg.ARC_MIN_MS
            )
            # Different routes require different capture gates. This changes
            # only the earliest capture time, not the turning motor commands.
            if self.direction.startswith("NEXT_BRANCH_"):
                min_arc_ms = cfg.NEXT_BRANCH_MIN_MS
            elif self.direction.startswith("RACK_270_"):
                min_arc_ms = cfg.RACK_270_MIN_MS
            elif self.direction.startswith("TIGHT_"):
                actions = self.navigator.ROUTES[self.navigator.route]
                if (
                    self.navigator.index < len(actions)
                    and actions[self.navigator.index] == ("STOP", "1111")
                ):
                    min_arc_ms = cfg.DEPOT_ENTRY_MIN_MS
            if self.departed and arc_elapsed >= min_arc_ms and bits in self.capture:
                self.aligning = True
                print("TURN line_captured", bits)
                return "ALIGNING"
            return "TURNING"

        # The capture phase is over. Reuse the original low-speed alignment
        # helpers and finish on either 0110 (centred line) or 1111 (wide line).
        self.navigator._remember_side(values)
        self.navigator._search(turning=True)
        if bits == "0110" or bits == "1111":
            self.navigator.follower.update(values)
            return "FINISHED"

        self.centered_at = None
        return "ALIGNING"
