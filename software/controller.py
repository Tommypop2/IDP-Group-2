"""Execute *one* Navigator movement at a time, without route decisions.

Navigator contract (as returned by navigation.navigator.Navigator.next_move):
    ((direction, turn_type), (next_node, new_heading), stop_condition)

    direction: forward / backward / left / right
    turn_type: standard / tight / rack / inverted
    stop_condition: callable taking four 0/1 IR readings
"""

from timer import Timer
from utime import ticks_ms, ticks_diff
import config as cfg
from movement_turn import Turner
from movement_reverse import ReverseController
from straight_controller import StraightController
from navigation.graph import (
    AIL_LOWER_CORNERS, BIL_LOWER_CORNERS, A1L_CORNER, B1L_CORNER,
    RED_DEPOT_2_CORNER, GREEN_DEPOT_1_CORNER,
)


class Controller:
    def __init__(self, sensors, follower, navigator, timer: Timer, gripper=None,
                 hall_source=None, red_led=None, green_led=None,
                 initial_node=None):
        self.sensors = sensors
        self.follower = follower
        self.left_motor = follower.left_motor
        self.right_motor = follower.right_motor
        self.navigator = navigator
        self.timer = timer
        self.turner = Turner(self)
        self.reverser = ReverseController(self)
        self.crossing = StraightController(self)
        self.mode = "IDLE"
        self.active_move = None
        self.next_state = None
        self.stop_condition = None
        self.last_side = 0
        self.lost_since = None
        self.stop_armed = False
        self.phase_started_ms = None
        self.error = None

        # High-level execution state, independent of the current motor mode.
        # Navigator chooses every destination; no visit order is stored here.
        self.gripper = gripper
        self.hall_source = hall_source
        self.red_led = red_led
        self.green_led = green_led
        self.phase = "IDLE"
        self.last_node = initial_node
        self.confirmed_moves = 0
        self.hall_started = None
        self.pickup_pole = "DISTRACTOR"

    def start_next_move(self, reverse_clearance_ms=800, instruction=None):
        """Ask Navigator once for one move; never plan additional moves.
        """
        if self.mode != "IDLE":
            raise RuntimeError("Confirm or reset the current move first")
        if instruction is None:
            instruction = self.navigator.next_move()
        if instruction is None:
            self.stop()
            return "NO_MOVE"
        if len(instruction) != 3:
            raise ValueError("Navigator must return (movement, next_state, stop)")
        movement, next_state, stop_condition = instruction
        if (not isinstance(movement, tuple) or len(movement) != 2
                or not isinstance(next_state, tuple) or len(next_state) != 2
                or not callable(stop_condition)):
            raise ValueError("Invalid Navigator movement format")
        direction, turn_type = movement
        if direction not in ("forward", "backward", "left", "right"):
            raise ValueError("Unsupported direction: " + str(direction))
        if turn_type not in ("standard", "tight", "rack", "inverted"):
            raise ValueError("Unsupported turn type: " + str(turn_type))
        if turn_type == "rack" and direction not in ("left", "right"):
            # The current physical rack algorithm is a sideways branch turn.
            # Do not silently interpret a forward/backward rack move as a turn.
            raise ValueError("Unsupported rack movement: " + str(movement))

        self.active_move = movement
        self.next_state = next_state
        self.stop_condition = stop_condition
        self.stop_armed = False
        self.lost_since = None
        self.last_side = 0
        self.error = None
        self.phase_started_ms = None
        self.edge_seen_ms = None
        print("MOVE", movement, "to", next_state)
        if turn_type == "rack":
            self.reverser.begin_timed(cfg.SKIPPED_RACK_REVERSE_MS)
            self.mode = "RACK_PRE_REVERSE"
        elif direction == "backward":
            self.reverser.begin_to_condition(reverse_clearance_ms)
            self.mode = "REVERSING"
        elif direction == "forward":
            self.crossing.begin(self.sensors.read())
            self.mode = "CROSSING"
        else:
            self.turner.begin(direction, turn_type)
            self.mode = "TURNING"
        return "MOVING"

    def update_motion(self):
        """Advance one physical movement; used by the full controller FSM.

        May also be called directly by isolated movement tests.
        """
        if self.mode == "IDLE":
            return "IDLE"
        if self.mode == "AWAITING_CONFIRMATION":
            return "MOVE_COMPLETE"
        if self.mode == "FAILED":
            return self.error
        now = ticks_ms()

        if self.mode == "RACK_PRE_REVERSE":
            result = self.reverser.update()
            if result == "FINISHED":
                self.mode = "RACK_PRE_FOLLOW"
                self.phase_started_ms = now
                self._timed_forward_follow()
            return "MOVING"

        if self.mode == "RACK_PRE_FOLLOW":
            if ticks_diff(now, self.phase_started_ms) < cfg.SKIPPED_RACK_FOLLOW_MS:
                self._timed_forward_follow()
                return "MOVING"
            direction, turn_type = self.active_move
            self.turner.begin(direction, turn_type, skip_forward_approach=True)
            self.mode = "TURNING"
            return "MOVING"

        if self.mode in ("TURNING", "ALIGNING"):
            result = self.turner.update()
            if result == "TURN_FAILED":
                return self._fail(result)
            if result == "FINISHED":
                direction, turn_type = self.active_move
                # On the depot-bound edges immediately after A1L/B1L, reversing
                # can detect the corner we just left, not the destination.
                # All depot routes from these rack corners share these edges.
                source_name = (
                    self.last_node.name if self.last_node is not None else None
                )
                destination_name = self.next_state[0].name
                skip_inverted_reverse = (
                    (source_name == "A1L_CORNER"
                     and destination_name == "RED_DEPOT_2_CORNER")
                    or (source_name == "B1L_CORNER"
                        and destination_name == "GREEN_DEPOT_1_CORNER")
                )
                if (turn_type == "inverted"
                        and direction in ("left", "right")
                        and not skip_inverted_reverse):
                    # Other physical 270-degree turns still reverse to the
                    # nearby junction using Navigator's stop condition.
                    self.reverser.begin_to_condition(0)
                    self.phase_started_ms = now
                    self.mode = "INVERTED_REVERSE"
                    print("270 captured; reversing to junction")
                else:
                    if skip_inverted_reverse and turn_type == "inverted":
                        print("270 depot exit: skip reverse at", source_name)
                    self.mode = "FOLLOWING"
                    self.lost_since = None
                    # A stop condition is meaningful only after ordinary line has
                    # been seen following physical line capture.
                    self.stop_armed = False
            elif result == "ALIGNING":
                self.mode = "ALIGNING"
            return "MOVING"

        if self.mode == "CROSSING":
            result = self.crossing.update()
            if result == "LOST":
                return self._fail("LOST")
            if result == "FINISHED":
                self.mode = "FOLLOWING"
                self.lost_since = None
                self.stop_armed = False
            return "MOVING"

        if self.mode == "INVERTED_REVERSE":
            # Keep this reverse within the same inverted movement: do not
            # request another Navigator move or enter forward line following.
            if ticks_diff(now, self.phase_started_ms) >= cfg.INVERTED_REVERSE_TIMEOUT_MS:
                return self._fail("INVERTED_REVERSE_TIMEOUT")
            result = self.reverser.update(self.stop_condition)
            if result == "FINISHED":
                print("270 reverse: junction reached")
                return self._complete_move()
            if result != "MOVING":
                return self._fail(result)
            return "MOVING"

        if self.mode == "REVERSING":
            result = self.reverser.update(self.stop_condition)
            if result == "FINISHED":
                return self._complete_move()
            if result != "MOVING":
                return self._fail(result)
            return "MOVING"

        if self.mode == "FOLLOWING":
            return self._follow_to_stop(now)

        raise ValueError("Unexpected Controller mode: " + str(self.mode))

    def confirm_move(self):
        """Confirm the finished movement using the new Navigator position API.

        The high-level Controller workflow controls cargo updates using Navigator's
        set_box_polarity/clear_box_polarity methods. Movement does not choose
        destinations or inspect the path graph.
        If Navigator raises, the robot stays parked awaiting confirmation.
        """
        if self.mode != "AWAITING_CONFIRMATION":
            raise RuntimeError("No finished move to confirm")
        node, heading = self.next_state
        self.navigator.set_state(node, heading)
        self.active_move = None
        self.next_state = None
        self.stop_condition = None
        self.mode = "IDLE"
        return "CONFIRMED"

    def reset(self):
        """Stop, discard the unconfirmed movement; does not alter Navigator."""
        self.stop()
        self.mode = "IDLE"
        self.active_move = None
        self.next_state = None
        self.stop_condition = None
        self.error = None

    def _complete_move(self):
        self.stop()
        self.mode = "AWAITING_CONFIRMATION"
        return "MOVE_COMPLETE"

    def _fail(self, code):
        self.stop()
        self.error = code
        self.mode = "FAILED"
        return code

    def _follow_to_stop(self, now):
        values = self.sensors.read()
        count = sum(values)
        self._check_rack_exit(values, now)
        # Slow only the final line-following phase into a rack pickup branch.
        # This does not affect the timed forward approach before a Rack Move.
        rack_destination = self.next_state[0].node_type() == "rack"
        forward_scale = (
            cfg.BRANCH_FORWARD_SPEED / cfg.BASE_SPEED
            if rack_destination else 1.0
        )
        if 0 < count <= 2 and not self.stop_condition(values):
            self.stop_armed = True
        if self.stop_armed and self.stop_condition(values):
            return self._complete_move()
        if count >= 3:
            self.lost_since = None
            if rack_destination:
                self._drive(cfg.BRANCH_FORWARD_SPEED, cfg.BRANCH_FORWARD_SPEED)
            else:
                self._drive(cfg.BASE_LEFT_SPEED, cfg.BASE_RIGHT_SPEED)
            return "MOVING"
        return self._follow_or_recover(
            values, now,
            forward_speed_scale=forward_scale,
            proportional_gain=(cfg.BRANCH_PROPORTIONAL_GAIN
                               if rack_destination else None),
        )

    def _check_rack_exit(self, values, now):
        """Heading south down a lower-rack corner column, the edge sensors
        light up at every spur. If they stay dark for RACK_EXIT_NO_EDGE_MS we
        must already be past X1L (missed spurs), so re-anchor Navigator at
        X1L heading towards the first depot corner."""
        node, heading = self.next_state
        if heading != "south":
            return
        if node in AIL_LOWER_CORNERS:
            corner, depot_corner = A1L_CORNER, RED_DEPOT_2_CORNER
        elif node in BIL_LOWER_CORNERS:
            corner, depot_corner = B1L_CORNER, GREEN_DEPOT_1_CORNER
        else:
            return
        if self.edge_seen_ms is None or values[0] or values[3]:
            self.edge_seen_ms = now
            return
        if ticks_diff(now, self.edge_seen_ms) < cfg.RACK_EXIT_NO_EDGE_MS:
            return
        print("RACK EXIT: no edges for", cfg.RACK_EXIT_NO_EDGE_MS,
              "ms; assuming past", corner.name, "(was heading to", node.name + ")")
        self.navigator.set_state(corner, "south")
        self.last_node = corner
        self.next_state = (depot_corner, "south")

    def _follow_or_recover(self, values, now, forward_speed_scale=1.0,
                           proportional_gain=None):
        count = sum(values)
        if 0 < count <= 2:
            self.lost_since = None
            self._remember_side(values)
            self.follower.update(
                values, forward_speed_scale=forward_speed_scale,
                proportional_gain=proportional_gain,
            )
            return "MOVING"
        if self.lost_since is None:
            self.lost_since = now
        if ticks_diff(now, self.lost_since) >= cfg.LINE_RECOVERY_MS:
            return self._fail("LOST")
        self._search(speed_scale=forward_speed_scale)
        return "MOVING"

    def _timed_forward_follow(self):
        values = self.sensors.read()
        count = sum(values)
        scale = cfg.SKIPPED_RACK_FOLLOW_SPEED_SCALE
        if 0 < count <= 2:
            self._remember_side(values)
            self.follower.update(values, forward_speed_scale=scale)
        elif count >= 3:
            self._drive(cfg.BASE_LEFT_SPEED * scale,
                        cfg.BASE_RIGHT_SPEED * scale)
        else:
            self._search(speed_scale=scale)

    def _remember_side(self, values):
        count = sum(values)
        if count == 0 or count >= 3:
            return
        left = 3 * values[0] + values[1]
        right = values[2] + 3 * values[3]
        self.last_side = -1 if left > right else (1 if right > left else 0)

    def _search(self, turning=False, speed_scale=1.0):
        correction = cfg.ARC_ALIGN_STEP * self.last_side
        left = cfg.ARC_ALIGN_LEFT_PWM if turning else cfg.BASE_SPEED
        right = cfg.ARC_ALIGN_RIGHT_PWM if turning else cfg.BASE_SPEED
        self._drive(left * speed_scale + correction,
                    right * speed_scale - correction)

    def _drive(self, left, right):
        left = max(-100, min(100, left))
        right = max(-100, min(100, right))
        if left >= 0:
            self.left_motor.Forward(left)
        else:
            self.left_motor.Reverse(-left)
        if right >= 0:
            self.right_motor.Forward(right)
        else:
            self.right_motor.Reverse(-right)

    def stop(self):
        self.follower.stop()

    # ==== Full robot coordination (formerly main.RobotRuntime) ==============

    def start(self):
        if self.phase != "IDLE":
            raise RuntimeError("Robot already started")
        if (self.gripper is None or self.hall_source is None
                or self.red_led is None or self.green_led is None
                or self.last_node is None):
            raise RuntimeError("Full mission requires gripper, Hall source, LEDs and initial Node")
        # The latest Navigator initialises box=None in its own constructor.
        if self.gripper.prepare_pickup("lower") != "PREPARING":
            return self._fail_runtime("Initial gripper preparation failed")
        self.phase = "PREPARING"
        return "RUNNING"

    def _fail_runtime(self, reason):
        self.stop()
        self.phase = "FAILED"
        self.error = str(reason)
        print("ROBOT FAILED:", self.error)
        return "FAILED"

    def _start_next_move(self):
        """Check pickup height, then allow Controller to request one move.

        Peek is read-only: next_move() does not update the Navigator.
        Its output is also used by the Controller to select a physical action.
        """
        try:
            instruction = self.navigator.next_move()
        except Exception as error:
            return self._fail_runtime("Navigator.next_move: " + str(error))
        if instruction is None:
            nav = self.navigator
            # Only Navigator's exhausted task sequence plus a confirmed START
            # arrival means success. No path is NOT a successful finish.
            from navigation.graph import START
            if nav.target is None and self.last_node == START and self.confirmed_moves:
                self.stop()
                self.phase = "COMPLETE"
                print("LEVEL 1 COMPLETE: returned to START")
                return "COMPLETE"
            return self._fail_runtime("Navigator returned NO_MOVE before completing route")

        next_node = instruction[1][0]
        if next_node.node_type() == "rack" and not self.navigator.is_carrying():
            level = next_node.node_level()
            if not self.gripper.ready_for_pickup(level):
                if self.gripper.prepare_pickup(level) != "PREPARING":
                    return self._fail_runtime("Cannot prepare gripper for " + next_node.name)
                self.phase = "PREPARING"
                return "RUNNING"

        # The controller requires an initial physical clearance to reverse
        # away from a depot; this does not influence Navigator's chosen path.
        clearance = 500 if self.last_node.node_type() == "depot" else 800
        try:
            result = self.start_next_move(reverse_clearance_ms=clearance,
                                          instruction=instruction)
        except Exception as error:
            return self._fail_runtime("Controller.start_next_move: " + str(error))
        if result != "MOVING":
            return self._fail_runtime("Controller could not start move: " + str(result))
        self.phase = "DRIVING"
        return "RUNNING"

    def _confirm_and_continue(self, cargo_event=None, pole=None):
        """Acknowledge movement and notify Navigator of real cargo events.

        Rack: confirm node BEFORE loading cargo, so the visited rack is
        removed from Navigator's visit list. Depot: clear cargo BEFORE
        confirming node, preventing the unchanged Navigator from attempting
        to remove a depot from its rack visit list.
        """
        next_node = self.next_state[0]
        try:
            if cargo_event == "unloaded":
                self.navigator.clear_box_polarity()
            self.confirm_move()
            if cargo_event == "loaded":
                self.navigator.set_box_polarity(pole)
        except Exception as error:
            return self._fail_runtime("Navigator state confirmation: " + str(error))
        self.last_node = next_node
        self.confirmed_moves += 1
        print("CONFIRMED:", next_node.name,
              "carrying:", self.navigator.is_carrying())
        return self._start_next_move()

    def _arrived(self, now):
        node = self.next_state[0]
        node_type = node.node_type()
        if node_type == "rack":
            if self.navigator.is_carrying():
                return self._fail_runtime("Reached a rack while already carrying cargo")
            if not self.gripper.ready_for_pickup(node.node_level()):
                return self._fail_runtime("Wrong gripper height at " + node.name)
            self.hall_started = now
            self.hall_source.pickup = node.name
            self.pickup_pole = "DISTRACTOR"
            self.phase = "READ_HALL"
            return self._read_hall(now)
        if node_type == "depot":
            if not self.navigator.is_carrying():
                return self._fail_runtime("Reached a depot without cargo")
            self.gripper.begin_drop()
            self.phase = "DROPPING"
            return "RUNNING"
        return self._confirm_and_continue()

    def _read_hall(self, now):
        node = self.next_state[0]
        if ticks_diff(now, self.hall_started) < cfg.HALL_READ_DELAY_MS:
            if cfg.HALL_MODE != "DISABLED" and self.pickup_pole == "DISTRACTOR":
                self.pickup_pole = self.hall_source.read_pole()
            return "RUNNING"

        if cfg.HALL_MODE == "DISABLED":
            print("Hall disabled; skipped", node.name)
            return self._confirm_and_continue()

        pole = self.pickup_pole
        print("HALL:", node.name, pole)
        if pole == "DISTRACTOR":
            return self._confirm_and_continue()
        if pole not in ("NORTH", "SOUTH"):
            return self._fail_runtime("Unexpected Hall result: " + str(pole))
        if self.gripper.begin_pickup(pole, node.node_level()) != "GRIPPING":
            return self._fail_runtime("Cannot start pickup at " + node.name)
        self.phase = "GRIPPING"
        return "RUNNING"

    def update(self):
        """Advance the whole robot once per main-loop iteration.

        All routing decisions belong to Navigator; this method only dispatches
        motor motion, Hall sensing, gripper actions, and state confirmations.
        """
        if self.phase in ("FAILED", "COMPLETE", "IDLE"):
            return self.phase
        now = ticks_ms()
        if self.timer.update() < 30000:
            self.phase = "DRIVING"
            self.navigator.return_to_start()
            return "RUNNING"
        if self.phase == "PREPARING":
            state, _ = self.gripper.update()
            if state == "READY":
                return self._start_next_move()
            return "RUNNING"

        if self.phase == "DRIVING":
            result = self.update_motion()
            if result == "MOVE_COMPLETE":
                return self._arrived(ticks_ms())
            if result != "MOVING":
                return self._fail_runtime("Controller stopped: " + str(result))
            return "RUNNING"

        if self.phase == "READ_HALL":
            return self._read_hall(now)

        if self.phase == "GRIPPING":
            state, pole = self.gripper.update()
            if state == "COMPLETE":
                if pole not in ("NORTH", "SOUTH"):
                    return self._fail_runtime("Gripper returned no cargo pole")
                color = "red" if pole == "NORTH" else "green"
                self.red_led.value(color == "red")
                self.green_led.value(color == "green")
                return self._confirm_and_continue(cargo_event="loaded", pole=color)
            return "RUNNING"

        if self.phase == "DROPPING":
            state, _ = self.gripper.update()
            if state == "COMPLETE":
                self.red_led.off()
                self.green_led.off()
                self.gripper.begin_depot_exit()
                self.phase = "DEPOT_EXIT_PREP"
            return "RUNNING"

        if self.phase == "DEPOT_EXIT_PREP":
            state, _ = self.gripper.update()
            if state == "COMPLETE":
                return self._confirm_and_continue(cargo_event="unloaded")
            return "RUNNING"

        return self._fail_runtime("Unexpected hardware phase: " + str(self.phase))
