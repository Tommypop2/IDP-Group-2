"""Non-blocking turn strategies for Navigator's (direction, turn_type) API.

Turner is the only class called by Controller. It dispatches to one of:
    StandardTurn, TightTurn, PatternTightTurn, InvertedTurn, RackTurn.

The five strategies share the basic arc/IR timing machinery in BaseTurn,
but each owns its physical direction, speeds, and capture behaviour.
No route, node, cargo, or Navigator stop condition is handled here.
"""

from utime import ticks_ms, ticks_diff
import config as cfg


class BaseTurn:
    turn_type = None

    def __init__(self, controller):
        self.controller = controller
        self.phase = "IDLE"
        self.direction = None
        self.physical_side = None
        self.started = None
        self.arc_started = None
        self.arc_speeds = None
        self.min_arc_ms = 0
        self.departure_patterns = ()
        self.capture_patterns = ()
        self.departed = False
        self.pre_approach = False

    def _physical_side(self, direction):
        return direction

    def _needs_approach(self):
        return False

    def _configure(self):
        """Subclass sets arc_speeds and min_arc_ms."""
        raise NotImplementedError

    def begin(self, direction, skip_forward_approach=False):
        self.direction = direction
        self.physical_side = self._physical_side(direction)
        side = self.physical_side
        self._configure()

        self.started = ticks_ms()
        self.departed = False
        self.pre_approach = (
            self._needs_approach() and not skip_forward_approach
        )
        self.arc_started = None if self.pre_approach else self.started
        self.phase = "APPROACH" if self.pre_approach else "TURNING"

        # These patterns have the same physical-left/right meaning for all turns.
        self.departure_patterns = (
            ("0000", "1000") if side == "left" else ("0000", "0001")
        )
        self.capture_patterns = (
            ("1100", "0100", "0110", "0010") if side == "left"
            else ("0011", "0010", "0110", "0100")
        )

        if self.pre_approach:
            self.controller._drive(80, 80)
        else:
            self.controller._drive(*self.arc_speeds)
        print("TURN begin", direction, self.turn_type, "physical", side)

    def _capture(self, values, bits, now):
        """Normal turns first see a new line, then align its centre."""
        if bits in self.capture_patterns:
            self.phase = "ALIGNING"
            print("TURN line captured", bits)
            return "ALIGNING"
        return None

    def _special_update(self, now):
        """Optional extra phase after capture (only RackTurn uses this)."""
        return None

    def _capture_permitted(self, values, bits, now):
        """Normal turn: old-line departure plus minimum arc time."""
        return (self.departed
                and ticks_diff(now, self.arc_started) >= self.min_arc_ms)

    def update(self):
        now = ticks_ms()
        if ticks_diff(now, self.started) >= cfg.ARC_TIMEOUT_MS:
            self.controller.stop()
            self.phase = "FAILED"
            return "TURN_FAILED"

        if self.phase == "APPROACH":
            if ticks_diff(now, self.started) < 900:
                return "TURNING"
            self.phase = "TURNING"
            self.arc_started = now

        special_result = self._special_update(now)
        if special_result is not None:
            return special_result

        values = self.controller.sensors.read()
        bits = "".join(str(value) for value in values)
        if self.phase == "TURNING":
            self.controller._drive(*self.arc_speeds)
            if bits in self.departure_patterns:
                self.departed = True
            if self._capture_permitted(values, bits, now):
                captured = self._capture(values, bits, now)
                if captured is not None:
                    return captured
            return "TURNING"

        if self.phase == "ALIGNING":
            self.controller._remember_side(values)
            if bits in ("0110", "1111"):
                # Capturing the line does not confirm Navigator's destination.
                if bits == "0110":
                    self.controller.follower.update(values)
                else:
                    self.controller._drive(cfg.BASE_LEFT_SPEED,
                                           cfg.BASE_RIGHT_SPEED)
                self.phase = "FINISHED"
                return "FINISHED"
            self.controller._search(turning=True)
            return "ALIGNING"

        raise ValueError("Turner.update in invalid phase " + str(self.phase))


class StandardTurn(BaseTurn):
    """Ordinary 90-degree arc, followed by centre-line alignment."""

    turn_type = "standard"

    def _configure(self):
        self.arc_speeds = (
            cfg.ARC_LEFT_DRIVE if self.physical_side == "left"
            else cfg.ARC_RIGHT_DRIVE
        )
        self.min_arc_ms = cfg.ARC_MIN_MS


class TightTurn(BaseTurn):
    """Timed tight turn, optionally preceded by a 900 ms approach.

    The optional minimum turn time overrides the normal depot-entry value.
    After that time we still need to capture and align to the new line.
    """

    turn_type = "tight"

    def __init__(self, controller, min_arc_ms=None, is_rack=False):
        super().__init__(controller)
        self.custom_min_arc_ms = min_arc_ms
        self.is_rack = is_rack

    def begin(self, direction, skip_forward_approach=False):
            super().begin(direction, skip_forward_approach)
            # Update capture patterns
            if not self.is_rack:
                return
            self.physical_side = self._physical_side(direction)
            side = self.physical_side        
            self.capture_patterns = ("1000") if side == 'right' else ("0001") 
        
    def _needs_approach(self):
        return True

    def _configure(self):
        self.arc_speeds = (
            (-80, 50) if self.physical_side == "left" else (50, -80)
        )
        self.min_arc_ms = (
            self.custom_min_arc_ms
            if self.custom_min_arc_ms is not None
            else cfg.DEPOT_ENTRY_MIN_MS
        )


class RackTurn(BaseTurn):
    """Rack arc: opposite outer IR captures, then timed opposite post-arc."""

    turn_type = "rack"

    def __init__(self, controller):
        super().__init__(controller)
        self.rack_align_speeds = None
        self.rack_post_arc_started = None

    def _configure(self):
        side = self.physical_side
        self.arc_speeds = (
            cfg.NEXT_BRANCH_ARC_LEFT_DRIVE if side == "left"
            else cfg.NEXT_BRANCH_ARC_RIGHT_DRIVE
        )
        self.min_arc_ms = cfg.NEXT_BRANCH_MIN_MS
        self.rack_align_speeds = (
            cfg.RACK_POST_ALIGN_ARC_RIGHT_DRIVE if side == "left"
            else cfg.RACK_POST_ALIGN_ARC_LEFT_DRIVE
        )
        self.rack_post_arc_started = None

    def _capture(self, values, bits, now):
        # Left Rack Turn -> rightmost IR; Right Rack Turn -> leftmost IR.
        outer_white = (
            values[3] == 1 if self.physical_side == "left"
            else values[0] == 1
        )
        if not outer_white:
            return None

        self.phase = "RACK_POST_ARC"
        self.rack_post_arc_started = now
        self.controller._drive(*self.rack_align_speeds)
        print("RACK outer line captured", bits,
              "post-arc opposite", self.physical_side,
              cfg.RACK_POST_ALIGN_ARC_MS, "ms")
        return "ALIGNING"

    def _special_update(self, now):
        if self.phase != "RACK_POST_ARC":
            return None
        # This is part of the same Rack Move, not a new Navigator movement.
        # Run the full configured opposite-direction correction arc.
        if ticks_diff(now, self.rack_post_arc_started) < cfg.RACK_POST_ALIGN_ARC_MS:
            self.controller._drive(*self.rack_align_speeds)
            return "ALIGNING"
        self.phase = "FINISHED"
        return "FINISHED"

class PatternTightTurn(TightTurn):
    turn_type = "pattern_tight"

    def __init__(self, controller):
        super().__init__(controller)
        self.pattern_step = 0
        self.pattern_complete = False

    def begin(self, direction, skip_forward_approach=False):
        # Start a fresh pattern for each physical turn.
        self.pattern_step = 0
        self.pattern_complete = False
        super().begin(direction, skip_forward_approach)

    def _configure(self):
        super()._configure()
        self.min_arc_ms = 0

    def _capture_permitted(self, values, bits, now):
        if not self.departed:
            return False

        if self.pattern_complete:
            return True

        outer = (
            values[0] if self.physical_side == "right" else values[3]
        )

        expected = (1, 0, 1, 0)

        if outer == expected[self.pattern_step]:
            self.pattern_step += 1

            if self.pattern_step == 4:
                self.pattern_complete = True
                print("PATTERN: 1-0-1-0 complete; capture enabled")

        return False


class InvertedTurn(TightTurn):
    """Handle Navigator 'inverted' using a timed tight 90-degree turn.

    Follow the Navigator's left/right direction directly. This is no longer
    a physical opposite-direction 270-degree turn or a sensor-pattern turn.
    """

    turn_type = "inverted"

    def __init__(self, controller):
        super().__init__(controller, min_arc_ms=2000)


class Turner:
    """Public facade: Controller uses only begin() and update().

    The movement-specific classes are internal execution strategies. They never
    select routes or call Navigator. No changes to Controller are necessary.
    """

    def __init__(self, controller):
        self.controller = controller
        self.active_turn = None

    def begin(self, direction, turn_type, skip_forward_approach=False):
        if direction not in ("left", "right"):
            raise ValueError("Unsupported turn direction: " + str(direction))
        if turn_type == "standard":
            self.active_turn = StandardTurn(self.controller)
        elif turn_type == "tight":
            self.active_turn = TightTurn(self.controller)
        elif turn_type == "pattern_tight":
            self.active_turn = PatternTightTurn(self.controller)
        elif turn_type == "inverted":
            self.active_turn = TightTurn(self.controller,1000, True)
        elif turn_type == "rack":
            self.active_turn = RackTurn(self.controller)
        else:
            raise ValueError("Unsupported turn type: " + str(turn_type))
        self.active_turn.begin(direction, skip_forward_approach)

    def update(self):
        if self.active_turn is None:
            raise ValueError("Turner.update in invalid phase IDLE")
        return self.active_turn.update()

    @property
    def phase(self):
        return self.active_turn.phase if self.active_turn is not None else "IDLE"

    @property
    def direction(self):
        return self.active_turn.direction if self.active_turn is not None else None

    @property
    def turn_type(self):
        return self.active_turn.turn_type if self.active_turn is not None else None

    @property
    def physical_side(self):
        return (self.active_turn.physical_side
                if self.active_turn is not None else None)
