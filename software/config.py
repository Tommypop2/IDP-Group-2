"""Robot configuration: GPIO assignments and parameters to calibrate."""

# Replace each x with a real GPIO number once the wiring is confirmed
x = None

# Pin for 2 motors()
LEFT_DIR = 4
LEFT_PWM = 5
RIGHT_DIR = 7
RIGHT_PWM = 6

# Sensor order: left to right. Physical pins 32 and 34 are GPIO27 and GPIO28.
# -1 disables a sensor and returns black (0) during this test.
IR_PINS = [-1, 27, 28, -1]

# Base driving speed and proportional steering gain (will adjust)
BASE_SPEED = 35
PROPORTIONAL_GAIN = 8

# PWM speed percentage used for turning(will adjust)
TURN_SPEED = 30

# move forword to mske sure the prototype is at the centre of turning
JUNCTION_CENTER_MS = 200

# Ignore repeated readings from the same junction for a short period
JUNCTION_COOLDOWN_MS = 350

# Maximum search time before considering out of the line, preventing infinte loop
SEARCH_TIMEOUT_MS = 2000

# A 180 turn is timed(will change depending on testing)
UTURN_MS = 1000

# Simulate pickup and unloading (will be removed later)
PICKUP_PAUSE_MS = 2000
UNLOAD_PAUSE_MS = 2000

