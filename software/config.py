"""Robot configuration: GPIO assignments and parameters to calibrate."""

# Pin for 2 motors()
LEFT_DIR = 4
LEFT_PWM = 5
RIGHT_DIR = 7
RIGHT_PWM = 6

# Sensor order: physical left to right. Outer pins checked on 2026-11-12.
# Physical pins 32 and 34 are GPIO27 and GPIO28.
IR_PINS = [8, 9, 10, 11]

# Default forward command for navigation.
BASE_SPEED = 85
# Separate base commands for normal line following.
BASE_LEFT_SPEED = 85
BASE_RIGHT_SPEED = 85

# Forward base PWM only while travelling inside an A/B rack pickup branch.
# Normal line following and the post-reverse short follow are unchanged.
BRANCH_FORWARD_SPEED = 60
# Reverse along the line also uses the same base PWM.
REVERSE_LEFT_SPEED = 85
REVERSE_RIGHT_SPEED = 85
PROPORTIONAL_GAIN = 45
BRANCH_PROPORTIONAL_GAIN = 70
# The grabber is off-centre to the right of the line sensors, so on the
# lower B rack spurs its right edge hits the rack. While following those
# spurs, steer towards this error instead of 0 (sensor weight units).
# Positive = ride LEFT of the line. Anything in (0, 1.5] settles on the
# 0110/0010 edge (~half a sensor spacing left); larger values just converge
# faster. Keep <= 1.5 so we never ride out to 0000 (the rack-arrival stop).
B_LOWER_BRANCH_ERROR_OFFSET = 0.75
# Separate steering strength for reversing along the line.
# Start at 40; tune on the actual robot if it oscillates.
REVERSE_PROPORTIONAL_GAIN = 40
# After the reverse sensors return to 0110, keep 30% of the last
# correction for 60 ms to help straighten the robot's heading.
REVERSE_OVERSHOOT_MS = 150
REVERSE_OVERSHOOT_FACTOR = 0.50

# Maximum time to reverse from a rack/loading spur to the four-white junction.
REVERSE_TIMEOUT_MS = 600000

# Minimum time included in a straight junction crossing.
JUNCTION_CENTER_MS = 200

# Maximum search time before considering out of the line, preventing infinte loop
SEARCH_TIMEOUT_MS = 2000

# If the line disappears, try a small forward arc before reporting LOST.
LINE_RECOVERY_MS = 650
STRAIGHT_CROSS_TIMEOUT_MS = 2000
# Wait until the car passes through the junction before accepting an exit line.
STRAIGHT_MIN_MS = 65

# Forward arc commands: (left PWM %, right PWM %).
# Trials 2026-11-12: LEFT passed with 120 ms alignment; RIGHT passed with 60 ms.
# Both followed the target line for 1 s. Retest LEFT with the shared 60 ms value.
# This is a PWM command ratio, not a measured wheel-speed ratio.
ARC_LEFT_DRIVE = (20.79, 90)
ARC_RIGHT_DRIVE = (90, 20.79)

# Separate forward-arc commands ONLY for moving to the next adjacent rack branch.
# (left PWM %, right PWM %); these default to the current normal arc values.
# Tuning these does not change LEFT/RIGHT, TIGHT, or RACK_270 turns.
NEXT_BRANCH_ARC_LEFT_DRIVE = (25, 90)
NEXT_BRANCH_ARC_RIGHT_DRIVE = (90, 25)

# Rack Move finishing alignment ONLY: an opposite-direction arc after the
# turner has captured and aligned the new line. Independent of the initial
# Rack Move arc speeds above; both motor commands drive forward.
RACK_POST_ALIGN_ARC_MS = 1100
RACK_POST_ALIGN_ARC_LEFT_DRIVE = (40, 100)
RACK_POST_ALIGN_ARC_RIGHT_DRIVE = (100, 40)
ARC_MIN_MS = 400  # Earliest line capture, NOT a timed turn-completion command.
# Minimum actual arc duration for TIGHT_LEFT/TIGHT_RIGHT, counted AFTER
# their existing 900 ms forward approach rather than from turn start.
TIGHT_ARC_MIN_MS = 3000
ARC_ALIGN_MS = 60
ARC_TIMEOUT_MS = 500000

# Initial low-speed alignment settings; calibrate on the actual chassis.
# Both outputs are forward. A positive PWM does not guarantee wheel movement.
ARC_ALIGN_LEFT_PWM = 60
ARC_ALIGN_RIGHT_PWM = 60
ARC_ALIGN_STEP = 32

# Simulate pickup and unloading (will be removed later)
PICKUP_PAUSE_MS = 2000
UNLOAD_PAUSE_MS = 2000


# Jaw servo: set the GPIO pin and the two measured angles (degrees).
JAW_SERVO_PIN = 15  # Servo 1, Pico physical pin 20
JAW_OPEN_ANGLE = 195  # Place the jaw here before starting the robot.
JAW_CLOSE_ANGLE = 135
JAW_TRAVEL_MS = 1000
SERVO_PWM_RELEASE_MS = 40

# Lift servo: fill in the wired GPIO and the measured endpoint angles (degrees).
LIFT_SERVO_PIN = 13
LIFT_UP_ANGLE = 180
LIFT_DOWN_ANGLE = 162
LIFT_TRAVEL_MS = 1000

# VL53L0X wiring from PicoBot_Pin_Map. LEFT and RIGHT are vehicle-relative.
LEFT_TOF_I2C = 0
LEFT_TOF_SDA = 20
LEFT_TOF_SCL = 21
RIGHT_TOF_I2C = 1
RIGHT_TOF_SDA = 18
RIGHT_TOF_SCL = 19

# Chassis polarity indicators. GP8 is already used by the line sensors.
CARGO_RED_LED_PIN = 16
CARGO_GREEN_LED_PIN = 12

# Hall sensor settings from hall-effect-test/main.py.
# GP28 = ADC2 (physical pin 34); ADC readings range from 0 to 65535.
HALL_ADC_PIN = 28
# Average 100 readings at startup for the no-magnet baseline. At pickup
# a single reading below baseline by more than the threshold means SOUTH.
HALL_THRESHOLD = 3000
HALL_SAMPLE_INTERVAL_MS = 200
# Keep the first detected pole until the pickup window ends.
HALL_READ_DELAY_MS = 1000

# Inclusive object distance range at a junction (mm). Set both after testing.
JUNCTION_OBJECT_MIN_MM = None  # Exclude the nearer wall.
JUNCTION_OBJECT_MAX_MM = None  # Exclude distant returns.


# Level 1 mission configuration.
# DISABLED: visit each rack and skip gripping; these are NOT confirmed Hall results.
# SIMULATED: explicitly supplied test poles; any missing rack is skipped.
# REAL: read the GP28 Hall ADC against the startup baseline.
HALL_MODE = "REAL"  # "DISABLED", "SIMULATED" or "REAL"
SIMULATED_HALL_RESULTS = {}  # e.g. {"A1L": "SOUTH", "B2L": "NORTH"}

# A skipped/neutral rack going to its adjacent rack backs out for a fixed
# duration, then starts NEXT_BRANCH_LEFT/RIGHT without looking for 3+ white.
SKIPPED_RACK_REVERSE_MS = 2500
# After the timed reverse, forward-follow more slowly before a short turn.
# 0.70 scales only the base forward PWM (70 -> 49).
# P gain, error formula and steering correction stay identical to normal follow.
SKIPPED_RACK_FOLLOW_SPEED_SCALE = 1
SKIPPED_RACK_FOLLOW_MS = 100

# Additional dynamic-route turn gates (the existing normal/tight gates are unchanged).
NEXT_BRANCH_MIN_MS = 800
RACK_270_MIN_MS = 3000
# Maximum reverse-search time after a physical inverted (270-degree) turn.
# This is part of that same Navigator movement, not an extra route step.
INVERTED_REVERSE_TIMEOUT_MS = 5000
# Leaving the racks south: no edge sensor for this long means we are past X1L.
RACK_EXIT_NO_EDGE_MS = 2000
DEPOT_ENTRY_MIN_MS = 400  # Existing immediate STOP 1111 tight-turn override.

# Only applies to STOP 0000 after a NEXT_BRANCH short turn.
# Once the line has been seen again, 0000 must persist for this long.
# Earlier/transient 0000 goes to normal line recovery instead of ARRIVED.
NEXT_BRANCH_STOP_BLACK_MS = 180

INITIAL_ROUTE_DIRECTION = "LEFT".lower()
