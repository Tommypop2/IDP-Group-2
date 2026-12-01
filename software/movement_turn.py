"""Non-blocking turn for the Navigator's (direction, turn_type) interface.

Only physical manoeuvres live here. No route, node, index, or cargo state.
Directions: left/right. Turn types: standard/tight/inverted/rack.
Standard/tight/inverted turns finish after centre-line capture and alignment.
Rack turns begin their opposite-direction post-arc as soon as the opposite outer
sensor sees white (subject to the existing departure and minimum-turn checks).
This does NOT mean the Navigator's destination/stop condition has been reached.
"""

from utime import ticks_ms, ticks_diff
import config as cfg


class Turner:
    def __init__(self, controller):
        self.controller = controller
        self.phase = "IDLE"
        self.direction = None
        self.turn_type = None
        self.physical_side = None
        self.started = None
        self.arc_started = None
        self.arc_speeds = None
        self.departure_patterns = ()
        self.capture_patterns = ()
        self.departed = False
        self.min_arc_ms = 0
        self.pre_approach = False
        self.tight_speeds = None
        self.rack_align_speeds = None
        self.rack_post_arc_started = None

    def begin(self, direction, turn_type, skip_forward_approach=False):
        if direction not in ("left", "right"):
            raise ValueError("Unsupported turn direction: " + str(direction))
        if turn_type not in ("standard", "tight", "inverted", "rack"):
            raise ValueError("Unsupported turn type: " + str(turn_type))

        self.direction = direction
        self.turn_type = turn_type
        # Inverted denotes the longer 270-degree turn, not the short 90.
        side = direction
        if turn_type == "inverted":
            side = "right" if direction == "left" else "left"
        self.physical_side = side
        self.tight_speeds = (-80, 50) if side == "left" else (50, -80)
        # Rack-only correction uses its own configurable opposite-direction arc.
        self.rack_align_speeds = (
            cfg.RACK_POST_ALIGN_ARC_RIGHT_DRIVE
            if side == "left" else cfg.RACK_POST_ALIGN_ARC_LEFT_DRIVE
        )
        self.rack_post_arc_started = None
        self.started = ticks_ms()
        self.departed = False
        self.pre_approach = (
            turn_type in ("tight", "inverted") and not skip_forward_approach
        )
        self.arc_started = None if self.pre_approach else self.started
        self.phase = "APPROACH" if self.pre_approach else "TURNING"

        if turn_type == "standard":
            self.arc_speeds = (
                cfg.ARC_LEFT_DRIVE if side == "left" else cfg.ARC_RIGHT_DRIVE
            )
            self.min_arc_ms = cfg.ARC_MIN_MS
        elif turn_type == "rack":
            # The physically tested adjacent-rack arc; no old action strings.
            self.arc_speeds = (
                cfg.NEXT_BRANCH_ARC_LEFT_DRIVE
                if side == "left" else cfg.NEXT_BRANCH_ARC_RIGHT_DRIVE
            )
            self.min_arc_ms = cfg.NEXT_BRANCH_MIN_MS
        else:
            self.arc_speeds = self.tight_speeds
            # The Navigator only emits tight for depot entry at present.
            self.min_arc_ms = (
                cfg.DEPOT_ENTRY_MIN_MS if turn_type == "tight"
                else cfg.RACK_270_MIN_MS
            )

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
        print("TURN begin", direction, turn_type, "physical", side)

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

        if self.phase == "RACK_POST_ARC":
            # This is part of the Rack Move, not a Navigator movement.
            # Force the independently configured alignment arc for its full duration.
            if ticks_diff(now, self.rack_post_arc_started) < cfg.RACK_POST_ALIGN_ARC_MS:
                self.controller._drive(*self.rack_align_speeds)
                return "ALIGNING"
            self.phase = "FINISHED"
            return "FINISHED"

        values = self.controller.sensors.read()
        bits = "".join(str(v) for v in values)
        if self.phase == "TURNING":
            self.controller._drive(*self.arc_speeds)
            if bits in self.departure_patterns:
                self.departed = True
            # Rack Move: start the opposite-direction post-arc as soon as
            # the OPPOSITE outer sensor sees the new white line.
            # Left turn -> rightmost IR; right turn -> leftmost IR.
            if (self.departed
                    and ticks_diff(now, self.arc_started) >= self.min_arc_ms):
                if self.turn_type == "rack":
                    outer_white = (
                        values[3] == 1 if self.physical_side == "left"
                        else values[0] == 1
                    )
                    if outer_white:
                        self.phase = "RACK_POST_ARC"
                        self.rack_post_arc_started = now
                        self.controller._drive(*self.rack_align_speeds)
                        print("RACK outer line captured", bits,
                              "post-arc opposite", self.physical_side,
                              cfg.RACK_POST_ALIGN_ARC_MS, "ms")
                        return "ALIGNING"
                elif bits in self.capture_patterns:
                    self.phase = "ALIGNING"
                    print("TURN line captured", bits)
                    return "ALIGNING"
            return "TURNING"
        if self.phase == "ALIGNING":
            self.controller._remember_side(values)
            if bits in ("0110", "1111"):
                # 1111 signals line capture in the original algorithm; the
                # outer Navigator stop condition is checked only *after* this.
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
