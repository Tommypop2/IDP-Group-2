"""Execute a fixed sequence of junction actions for each task state.

Line Test route: Start -> Rack B1L -> Loading Area 4 -> Start.
Start on the bottom white line, with the robot facing right on the map.
"""

from utime import ticks_ms, ticks_diff, sleep_ms
from config import (
    BASE_SPEED, TURN_SPEED, JUNCTION_CENTER_MS,
    JUNCTION_COOLDOWN_MS, SEARCH_TIMEOUT_MS, UTURN_MS,
)


class Navigator:
    # hard coding (need to change for the final design)
    ROUTES = {
        "GO_TO_PICKUP": ("LEFT", "STRAIGHT", "STRAIGHT", "LEFT"),
        "GO_TO_DEPOT": ("RIGHT", "RIGHT"),
        "RETURN_HOME": ("RIGHT", "STRAIGHT", "RIGHT", "STOP"),
    }

    def __init__(self, sensors, line_follower):
        self.sensors = sensors
        self.follower = line_follower
        self.left_motor = line_follower.left_motor
        self.right_motor = line_follower.right_motor
        self.route = None  # Current task(state)
        self.mode = "SEEKING"  # Current movement phase, e.g. FOLLOWING or TURNING.

    def set_route(self, task_state):
        # Start counting junctions from zero whenever a new task begins.
        self.route = task_state
        self.junction_index = 0  # Index of the next action in ROUTES
        self.junction_samples = 0  # Consecutive readings that look like a junction, prevent wrong decision
        self.blank_samples = 0  # Consecutive readings with all sensors on black
        self.junction_armed = False  # Whether it is a new junction, prevent identify the same junction multiple times
        self.mode = "SEEKING"
        self.mode_started = ticks_ms()
        self.pending_action = None  # LEFT, RIGHT, STRAIGHT, or STOP
        self.left_old_line = False  # To make sure that after turning, the middle 2 sensors detect the white line
        self.centred_samples = 0  # To make sure that after turning, consecutive middle 2 white readings are detected, prevent false decision
        self.last_junction_ms = ticks_ms() #reading the time from detected a junction to the new junction detected, prevent same junction detects multiple times

    def forward(self, speed=BASE_SPEED):
        # Drive both motors at the same speed
        self.left_motor.Forward(speed)
        self.right_motor.Forward(speed)

    def stop(self):
        self.follower.stop()

    def uturn(self):
        # 180 turn
        self.follower.turn_left(TURN_SPEED)
        sleep_ms(UTURN_MS)
        self.stop()

    def update(self):
        # Read the 4 sensors once per update.
        # values[0] is the leftmost sensor; values[3] is the rightmost. 0-3, left to right
        # White = 1, black = 0
        values = self.sensors.read()
        count = sum(values)
        now = ticks_ms()

        # 1. SEEKING: after starting or a U-turn, move forward to find the line
        if self.mode == "SEEKING":
            if 0 < count <= 2 and (values[1] or values[2]):
                self.mode = "FOLLOWING"
                self.junction_armed = True
                self.follower.update(values)
                return "MOVING"

            # if time is longer than time_out, then it is lost
            if ticks_diff(now, self.mode_started) >= SEARCH_TIMEOUT_MS:
                self.stop()
                return "LOST"
            
            #when it is not lost(time out), moving at 25% of duty cycle trying to find a line
            self.forward(25)
            return "MOVING"

        # 2. CENTERING: the sensors detect a junction before the wheel axle
        # reaches its centre. Move forward briefly before turning.
        if self.mode == "CENTERING":
            self.forward(35)
            if ticks_diff(now, self.mode_started) < JUNCTION_CENTER_MS:
                return "MOVING"

            # STOP is the final action when returning to the starting box.
            if self.pending_action == "STOP":
                self.stop()
                self.mode = "ARRIVED"
                return "ARRIVED"

            # STRAIGHT: cross the junction without turning.
            if self.pending_action == "STRAIGHT":
                self.mode = "CROSSING"
                self.mode_started = now
                return "MOVING"

            # LEFT or RIGHT: start rotating and look for the new line.
            self.mode = "TURNING"
            self.mode_started = now
            self.left_old_line = False
            self.centred_samples = 0
            return "MOVING"

        # 3. TURNING: pivot in place without using the normal LOST check.
        if self.mode == "TURNING":
            if self.pending_action == "LEFT":
                self.follower.turn_left(TURN_SPEED)
            else:
                self.follower.turn_right(TURN_SPEED)

            # First confirm that both middle sensors have left the old line (middle 2 balck) 
            if values[1] == 0 and values[2] == 0:
                self.left_old_line = True

            # After leaving the old line, look for white under the middle sensors
            # Require 3 consecutive centred readings to reject brief noise
            if self.left_old_line and (values[1] or values[2]):
                if values[0] == 0 and values[3] == 0:
                    self.centred_samples += 1
                else:
                    self.centred_samples = 0
            else:
                self.centred_samples = 0

            if self.centred_samples >= 3:
                self.stop()
                self.mode = "CROSSING"
                self.mode_started = now
                return "MOVING"

            # Stop if no new line is found before the search timeout.
            if ticks_diff(now, self.mode_started) >= SEARCH_TIMEOUT_MS:
                self.stop()
                return "TURN_FAILED"
            return "MOVING"

        
#小心bug——————————————————————————————————————————————————————————————————————————————————
        # 4. CROSSING: drive clear of the junction after turning or going straight.
        if self.mode == "CROSSING":
            self.forward()

            # Resume line following when a normal centred line is detected.
            if 0 < count <= 2 and (values[1] or values[2]):
                self.mode = "FOLLOWING"
                self.junction_armed = False
                self.last_junction_ms = now
                return "MOVING"
            return "MOVING"
#小心bug——————————————————————————————————————————————————————————————————————



        # 5. ARRIVED: the target has been reached; keep both motors stopped.
        if self.mode == "ARRIVED":
            self.stop()
            return "ARRIVED"

        # 6. FOLLOWING: follow the line or recognise the next junction.
        if count == 0:
            # Require five all-black readings to avoid reacting to one noisy sample.
            self.blank_samples += 1
            self.stop()
            if self.blank_samples >= 5:
                actions_done = self.junction_index == len(self.ROUTES[self.route])
                # An all-black reading at the end of a rack/loading spur means arrival.
                if actions_done and self.route != "RETURN_HOME":
                    self.mode = "ARRIVED"
                    return "ARRIVED"
                return "LOST"
            return "MOVING"

        self.blank_samples = 0

        # Three or more white sensors may indicate a T-junction or crossroads.
        if count >= 3:
            # Drive across the junction instead of calling LineFollower.update(),
            # which would stop the motors and return JUNCTION.
            self.forward()
            self.junction_samples += 1

            # Count a junction only after two readings and when detection is armed.
            if self.junction_armed and self.junction_samples >= 2:
                actions = self.ROUTES[self.route]
                if self.junction_index >= len(actions):
                    self.stop()
                    return "UNEXPECTED_JUNCTION"

                self.pending_action = actions[self.junction_index]
                print(self.route, "junction", self.junction_index + 1,
                      "->", self.pending_action)

                # The next junction will use the following route instruction.
                self.junction_index += 1
                self.junction_armed = False
                self.junction_samples = 0
                self.mode = "CENTERING"
                self.mode_started = now
            return "MOVING"

        # Otherwise, use the normal proportional line-following controller.
        self.junction_samples = 0
        if ticks_diff(now, self.last_junction_ms) >= JUNCTION_COOLDOWN_MS:
            self.junction_armed = True
        self.follower.update(values)
        return "MOVING"

