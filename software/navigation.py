"""Execute the existing route using confirmed sensor events and forward arcs."""

from utime import ticks_ms, ticks_diff, sleep_ms
import config as cfg


class Navigator:
    # Route instructions are unchanged. Sensor count does not choose direction.
    ROUTES = {
        "GO_TO_PICKUP": ("LEFT", "STRAIGHT", "STRAIGHT", "LEFT"),
        "GO_TO_DEPOT": ("RIGHT", "RIGHT"),
        "RETURN_HOME": ("RIGHT", "STRAIGHT", "RIGHT", "STOP"),
    }
    LINE_PATTERNS = ("1000", "1100", "0100", "0110", "0010", "0011", "0001")
    MIDDLE_PATTERNS = ("0100", "0110", "0010")

    def __init__(self, sensors, line_follower):
        self.sensors = sensors
        self.follower = line_follower
        self.left_motor = line_follower.left_motor
        self.right_motor = line_follower.right_motor
        self.route = None
        self.mode = "SEEKING"
        self.last_drive = (0, 0)
        self.fault_result = None
        self.turn_started = None
        self.pending_action = None
        self.left_old_line = False

    def set_route(self, task_state):
        self.stop()
        if task_state not in self.ROUTES:
            raise ValueError("Unknown route: " + str(task_state))
        self.route = task_state
        self.junction_index = 0
        self.blank_samples = 0
        self.junction_armed = False
        self.exit_confirmed = False
        self.mode = "SEEKING"
        self.mode_started = ticks_ms()
        self.last_junction_ms = self.mode_started
        self.pending_action = None
        self.left_old_line = False
        self.turn_started = None
        self.last_update = None
        self.fault_result = None
        self.recovering = False
        self.last_line_side = 0
        self.straight_branch_mask = 0
        self.straight_gap_since = None
        self.straight_recovery_drive = None
        self._clear_candidates()

    def _clear_candidates(self):
        # Confirmed events and the total turn clock survive a sampling gap.
        self.line_since = None
        self.leave_since = None
        self.capture_since = None
        self.align_since = None
        self.invalid_since = None
        self.lost_since = None
        self.exit_since = None
        self.junction_samples = 0
        self.blank_samples = 0

    def _drive(self, left, right):
        left = max(0, min(100, left))
        right = max(0, min(100, right))
        self.left_motor.Forward(left)
        self.right_motor.Forward(right)
        self.last_drive = (left, right)

    def forward(self, speed=cfg.BASE_SPEED):
        if self.pending_action == "STRAIGHT":
            self._drive(cfg.STRAIGHT_LEFT_PWM, cfg.STRAIGHT_RIGHT_PWM)
        else:
            self._drive(speed, speed)

    def stop(self):
        self.follower.stop()
        self.last_drive = (0, 0)

    def uturn(self):
        # The separate timed U-turn is unchanged by the arc implementation.
        self.follower.turn_left(cfg.TURN_SPEED)
        sleep_ms(cfg.UTURN_MS)
        self.stop()

    def _log(self, event, now, bits):
        if cfg.TURN_DEBUG:
            elapsed = ticks_diff(now, self.turn_started) if self.turn_started is not None else 0
            print("NAV", now, event, "mode", self.mode, "bits", bits,
                  "action", self.pending_action, "turn_ms", elapsed,
                  "left_old", self.left_old_line, "drive", self.last_drive)

    def _fail(self, result, reason, now, bits):
        self.stop()
        self.fault_result = result
        self._log(reason, now, bits)
        return result

    def _arc_drive(self):
        drive = cfg.ARC_LEFT_DRIVE if self.pending_action == "LEFT" else cfg.ARC_RIGHT_DRIVE
        self._drive(drive[0], drive[1])

    def _align_drive(self, side):
        # Negative side means line on the left. Both commands remain forward.
        correction = cfg.ARC_ALIGN_STEP * side
        self._drive(max(cfg.ARC_MIN_PWM, cfg.ARC_ALIGN_LEFT_PWM + correction),
                    max(cfg.ARC_MIN_PWM, cfg.ARC_ALIGN_RIGHT_PWM - correction))

    def _start_turn(self, now, bits):
        self.mode = "TURNING"
        self.mode_started = now
        self.turn_started = now
        self.left_old_line = False
        self.recovering = False
        self.last_line_side = 0
        self._clear_candidates()
        self._arc_drive()
        self._log("arc_started", now, bits)

    def _resume_following(self, now, values):
        self.mode = "FOLLOWING"
        self.mode_started = now
        self.turn_started = None
        self.junction_armed = False
        # Stable middle-line observations in CROSSING have confirmed exit.
        self.exit_confirmed = True
        self.last_junction_ms = now
        self.pending_action = None
        self._clear_candidates()
        self.follower.update(values)
        return "MOVING"

    def update(self):
        if self.fault_result is not None:
            self.stop()
            return self.fault_result

        # Read once per update; every decision uses this same observation.
        values = self.sensors.read()
        now = ticks_ms()
        if len(values) != 4 or any(value not in (0, 1) for value in values):
            return self._fail("LOST", "invalid_sensor_input", now, str(values))
        bits = "".join(str(value) for value in values)
        count = sum(values)
        if self.route not in self.ROUTES:
            return self._fail("LOST", "route_not_set", now, bits)
        if self.mode not in ("SEEKING", "FOLLOWING", "CENTERING", "TURNING", "CROSSING", "ARRIVED"):
            return self._fail("LOST", "invalid_mode", now, bits)

        if self.last_update is not None and ticks_diff(now, self.last_update) > cfg.MAX_SAMPLE_GAP_MS:
            self._clear_candidates()
        self.last_update = now

        # Check the original deadline before success checks or motor commands.
        if self.mode in ("TURNING", "CROSSING") and self.pending_action in ("LEFT", "RIGHT"):
            if self.turn_started is None:
                return self._fail("TURN_FAILED", "missing_turn_clock", now, bits)
            if ticks_diff(now, self.turn_started) >= cfg.ARC_TIMEOUT_MS:
                return self._fail("TURN_FAILED", "arc_timeout", now, bits)

        if self.mode == "SEEKING":
            if ticks_diff(now, self.mode_started) >= cfg.SEARCH_TIMEOUT_MS:
                return self._fail("LOST", "seek_timeout", now, bits)
            if bits in self.MIDDLE_PATTERNS:
                if self.line_since is None:
                    self.line_since = now
                if ticks_diff(now, self.line_since) >= cfg.LINE_CONFIRM_MS:
                    self.mode = "FOLLOWING"
                    self.junction_armed = True
                    self.exit_confirmed = True
                    self.line_since = None
                    self.follower.update(values)
                    return "MOVING"
            else:
                self.line_since = None
            self.forward(25)
            return "MOVING"

        if self.pending_action == "STRAIGHT" and self.mode in ("CENTERING", "CROSSING"):
            if self.mode == "CROSSING" and ticks_diff(now, self.mode_started) >= cfg.STRAIGHT_CROSS_TIMEOUT_MS:
                return self._fail("LOST", "straight_cross_timeout", now, bits)
            # A wide junction observation identifies side branches. Keep these
            # outer sensors out of steering until the whole crossing is over.
            if count >= 3:
                self.straight_branch_mask |= values[0] | (values[3] << 1)
            left_edge = values[0] if not (self.straight_branch_mask & 1) else 0
            right_edge = values[3] if not (self.straight_branch_mask & 2) else 0
            main_count = left_edge + values[1] + values[2] + right_edge
            if main_count:
                self.straight_gap_since = None
                error = (-3 * left_edge - values[1] + values[2] + 3 * right_edge) / main_count
                # While a branch is still under its outer sensor, a middle
                # sensor may also be seeing that branch. Do not steer into it.
                if ((self.straight_branch_mask & 1) and values[0] and error < 0) or ((self.straight_branch_mask & 2) and values[3] and error > 0):
                    error = 0
                correction = cfg.PROPORTIONAL_GAIN * error
                self._drive(cfg.STRAIGHT_LEFT_PWM + correction,
                            cfg.STRAIGHT_RIGHT_PWM - correction)
                # Remember only an unmasked edge or a clear ordinary line.
                # Branch readings must not seed a recovery direction.
                if left_edge or right_edge or bits in self.MIDDLE_PATTERNS:
                    self.straight_recovery_drive = self.last_drive
                else:
                    self.straight_recovery_drive = None
            else:
                # Bridge a short gap, but do not drive blind for the full
                # crossing timeout. This clock survives phase and sample gaps.
                self.line_since = None
                if self.straight_gap_since is None:
                    self.straight_gap_since = now
                if ticks_diff(now, self.straight_gap_since) >= cfg.STRAIGHT_GAP_MS:
                    return self._fail("LOST", "straight_main_line_lost", now, bits)
                if self.straight_recovery_drive is not None:
                    self._drive(*self.straight_recovery_drive)
                else:
                    self.forward()

        if self.mode == "CENTERING":
            if self.pending_action not in ("LEFT", "RIGHT", "STRAIGHT", "STOP"):
                return self._fail("LOST", "invalid_action", now, bits)
            entry_ms = cfg.ARC_ENTRY_MS if self.pending_action in ("LEFT", "RIGHT") else cfg.JUNCTION_CENTER_MS
            if ticks_diff(now, self.mode_started) < entry_ms:
                if self.pending_action != "STRAIGHT":
                    self.forward()
                return "MOVING"
            if self.pending_action == "STOP":
                self.stop()
                self.mode = "ARRIVED"
                return "ARRIVED"
            if self.pending_action == "STRAIGHT":
                self.mode = "CROSSING"
                self.mode_started = now
                self.line_since = None
                return "MOVING"
            self._start_turn(now, bits)
            return "MOVING"

        if self.mode == "TURNING":
            if self.pending_action not in ("LEFT", "RIGHT"):
                return self._fail("TURN_FAILED", "invalid_turn_action", now, bits)
            if self.recovering:
                # Do not repeat a fast left arc after an overshoot to the right.
                side = self.last_line_side
                if side == 0:
                    side = -1 if self.pending_action == "LEFT" else 1
                self._align_drive(side)
            else:
                self._arc_drive()

            if not self.left_old_line:
                departure = ("0000", "1000") if self.pending_action == "LEFT" else ("0000", "0001")
                if bits in departure:
                    if self.leave_since is None:
                        self.leave_since = now
                    if ticks_diff(now, self.leave_since) >= cfg.ARC_LEAVE_MS:
                        self.left_old_line = True
                        self.leave_since = None
                        self._log("departure_confirmed", now, bits)
                else:
                    self.leave_since = None
                # One observation cannot confirm both departure and capture.
                return "MOVING"

            if ticks_diff(now, self.turn_started) < cfg.ARC_MIN_MS:
                self.capture_since = None
                return "MOVING"
            if self.recovering:
                capture = ("1100", "0100", "0110", "0010", "0011")
            elif self.pending_action == "LEFT":
                capture = ("1100", "0100", "0110", "0010")
            else:
                capture = ("0011", "0010", "0110", "0100")
            if bits in capture:
                if self.capture_since is None:
                    self.capture_since = now
                if ticks_diff(now, self.capture_since) >= cfg.ARC_CAPTURE_MS:
                    self.mode = "CROSSING"
                    self.mode_started = now
                    self.capture_since = None
                    self.align_since = None
                    self.invalid_since = None
                    # Apply low drive now, not one fast-arc update later.
                    side = {"1100": -2, "0100": -1, "0110": 0, "0010": 1, "0011": 2}[bits]
                    if side:
                        self.last_line_side = side
                    self._align_drive(side)
                    self._log("line_captured", now, bits)
            else:
                self.capture_since = None
            return "MOVING"

        if self.mode == "CROSSING":
            if self.pending_action == "STRAIGHT":
                # Steering was already applied above. This time gates exit only.
                if ticks_diff(now, self.mode_started) < cfg.STRAIGHT_MIN_MS:
                    self.line_since = None
                    return "MOVING"
                if bits in self.MIDDLE_PATTERNS:
                    if self.line_since is None:
                        self.line_since = now
                    if ticks_diff(now, self.line_since) >= cfg.LINE_CONFIRM_MS:
                        return self._resume_following(now, values)
                else:
                    self.line_since = None
                return "MOVING"

            if self.pending_action not in ("LEFT", "RIGHT"):
                return self._fail("TURN_FAILED", "invalid_cross_action", now, bits)
            if bits not in self.LINE_PATTERNS:
                self.align_since = None
                if self.invalid_since is None:
                    self.invalid_since = now
                if ticks_diff(now, self.invalid_since) >= cfg.ARC_RECOVER_MS:
                    self.mode = "TURNING"
                    self.recovering = True
                    self.capture_since = None
                    self.invalid_since = None
                    side = self.last_line_side
                    if side == 0:
                        side = -1 if self.pending_action == "LEFT" else 1
                    self._align_drive(side)
                    self._log("recover_line", now, bits)
                # A short disturbance holds only the previous LOW-speed command.
                return "MOVING"

            self.invalid_since = None
            side = {"1000": -2, "1100": -2, "0100": -1, "0110": 0,
                    "0010": 1, "0011": 2, "0001": 2}[bits]
            if side:
                self.last_line_side = side
            self._align_drive(side)
            if bits == "0110":
                if self.align_since is None:
                    self.align_since = now
                if ticks_diff(now, self.align_since) >= cfg.ARC_ALIGN_MS:
                    self._log("alignment_confirmed", now, bits)
                    return self._resume_following(now, values)
            else:
                self.align_since = None
            return "MOVING"

        if self.mode == "ARRIVED":
            self.stop()
            return "ARRIVED"

        # FOLLOWING: check cooldown eligibility even on a junction observation.
        if not self.junction_armed:
            if not self.exit_confirmed:
                if bits in self.MIDDLE_PATTERNS:
                    if self.exit_since is None:
                        self.exit_since = now
                    if ticks_diff(now, self.exit_since) >= cfg.LINE_CONFIRM_MS:
                        self.exit_confirmed = True
                else:
                    self.exit_since = None
            if self.exit_confirmed and ticks_diff(now, self.last_junction_ms) >= cfg.JUNCTION_COOLDOWN_MS:
                self.junction_armed = True
                self.junction_samples = 0

        if count < 3:
            self.junction_samples = 0
        if count == 0:
            self.blank_samples += 1
            self.invalid_since = None
            self.stop()
            if self.lost_since is None:
                self.lost_since = now
            if ticks_diff(now, self.lost_since) >= cfg.LOST_CONFIRM_MS:
                actions_done = self.junction_index == len(self.ROUTES[self.route])
                # Existing docking convention retained; not a verified dock marker.
                if actions_done and self.route != "RETURN_HOME":
                    self.mode = "ARRIVED"
                    return "ARRIVED"
                return self._fail("LOST", "following_line_lost", now, bits)
            return "MOVING"

        self.blank_samples = 0
        self.lost_since = None
        if count >= 3:
            self.invalid_since = None
            if self.junction_armed:
                self.junction_samples += 1
                if self.junction_samples >= cfg.JUNCTION_CONFIRM_SAMPLES:
                    actions = self.ROUTES[self.route]
                    if self.junction_index >= len(actions):
                        return self._fail("UNEXPECTED_JUNCTION", "route_exhausted", now, bits)
                    action = actions[self.junction_index]
                    if action not in ("LEFT", "RIGHT", "STRAIGHT", "STOP"):
                        return self._fail("LOST", "invalid_route_action", now, bits)
                    self.pending_action = action
                    if action == "STRAIGHT":
                        self.straight_branch_mask = values[0] | (values[3] << 1)
                        self.straight_gap_since = None
                        self.straight_recovery_drive = None
                    print(self.route, "junction", self.junction_index + 1, "->", action)
                    self.junction_index += 1
                    self.junction_armed = False
                    self.exit_confirmed = False
                    self._clear_candidates()
                    self.mode = "CENTERING"
                    self.mode_started = now
                    if action in ("LEFT", "RIGHT") and cfg.ARC_ENTRY_MS == 0:
                        self._start_turn(now, bits)
                        return "MOVING"
            else:
                self.junction_samples = 0
            actions = self.ROUTES[self.route]
            if self.pending_action is None and self.junction_index < len(actions) and actions[self.junction_index] == "STRAIGHT":
                self._drive(cfg.STRAIGHT_LEFT_PWM, cfg.STRAIGHT_RIGHT_PWM)
            else:
                self.forward()
            return "MOVING"

        if bits not in self.LINE_PATTERNS:
            self.stop()
            if self.invalid_since is None:
                self.invalid_since = now
            if ticks_diff(now, self.invalid_since) >= cfg.LOST_CONFIRM_MS:
                return self._fail("LOST", "ambiguous_line_input", now, bits)
            return "MOVING"
        self.invalid_since = None
        self.follower.update(values)
        return "MOVING"
