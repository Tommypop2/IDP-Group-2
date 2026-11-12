"""Robot configuration: GPIO assignments and parameters to calibrate."""

# Replace each x with a real GPIO number once the wiring is confirmed
x = None

# Pin for 2 motors()
LEFT_DIR = 4
LEFT_PWM = 5
RIGHT_DIR = 7
RIGHT_PWM = 6

# Sensor order: physical left to right. Outer pins checked on 2026-11-12.
# Physical pins 32 and 34 are GPIO27 and GPIO28.
IR_PINS = [22, 27, 28, 26]

# Default forward command for navigation.
BASE_SPEED = 35
# Separate base commands for normal line following.
BASE_LEFT_SPEED = 43
BASE_RIGHT_SPEED = 35
PROPORTIONAL_GAIN = 16

# PWM percentage for the separate timed U-turn.
TURN_SPEED = 30

# Forward entry time for STRAIGHT and STOP. Arc turns use ARC_ENTRY_MS.
JUNCTION_CENTER_MS = 200

# Ignore repeated readings from the same junction for a short period
JUNCTION_COOLDOWN_MS = 350

# Maximum search time before considering out of the line, preventing infinte loop
SEARCH_TIMEOUT_MS = 2000

# Confirm observations without assuming that every update takes exactly 20 ms.
JUNCTION_CONFIRM_SAMPLES = 2
LINE_CONFIRM_MS = 60
LOST_CONFIRM_MS = 80
MAX_SAMPLE_GAP_MS = 100
STRAIGHT_CROSS_TIMEOUT_MS = 2000
# T-junction crossing: calibrated forward commands and minimum crossing time.
# STRAIGHT_MIN_MS starts after the JUNCTION_CENTER_MS entry phase.
STRAIGHT_LEFT_PWM = 43
STRAIGHT_RIGHT_PWM = 35
STRAIGHT_MIN_MS = 800
# Maximum continuous gap in the usable main-line readings during a crossing.
# Initial limit from the recorded T sequence; still requires a field test.
STRAIGHT_GAP_MS = 400

# Forward arc commands: (left PWM %, right PWM %).
# Trials 2026-11-12: LEFT passed with 120 ms alignment; RIGHT passed with 60 ms.
# Both followed the target line for 1 s. Retest LEFT with the shared 60 ms value.
# This is a PWM command ratio, not a measured wheel-speed ratio.
ARC_LEFT_DRIVE = (20.79, 90)
ARC_RIGHT_DRIVE = (90, 20.79)
ARC_ENTRY_MS = 0
ARC_MIN_MS = 400  # Earliest line capture, NOT a timed turn-completion command.
ARC_LEAVE_MS = 20
ARC_CAPTURE_MS = 20
ARC_ALIGN_MS = 60
ARC_RECOVER_MS = 100  # Tolerate brief invalid readings before low-speed recovery.
ARC_TIMEOUT_MS = 5000  # Includes departure, capture, alignment and all retries.

# Initial low-speed alignment settings; calibrate on the actual chassis.
# Both outputs are forward. A positive PWM does not guarantee wheel movement.
ARC_ALIGN_LEFT_PWM = 30
ARC_ALIGN_RIGHT_PWM = 30
ARC_ALIGN_STEP = 8
ARC_MIN_PWM = 1
TURN_DEBUG = True  # State/event logs only; do not print every sensor sample.

# A 180 turn is timed(will change depending on testing)
UTURN_MS = 1000

# Simulate pickup and unloading (will be removed later)
PICKUP_PAUSE_MS = 2000
UNLOAD_PAUSE_MS = 2000

