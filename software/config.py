"""Central GPIO assignments, hardware constants, and control parameters."""

# Confirm every pin from the PicoBot wiring diagram before filling this in.
PINS = {}

# Calibrate these values on the physical AGV and the actual course.
LINE_THRESHOLDS = {}
MOTOR_SETTINGS = {}
SAFETY_LIMITS = {}

TASK_STATES = (
    "IDLE",
    "SELECT_PICKUP",
    "GO_TO_PICKUP",
    "PICKUP",
    "IDENTIFY",
    "GO_TO_DEPOT",
    "DROP",
    "RETURN_HOME",
    "FINISHED",
    "ERROR",
)
