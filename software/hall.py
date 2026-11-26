"""Optional Hall sensor readings and mode validation for the cargo mission."""

from machine import ADC, Pin

import config as cfg
from sensors import GripperSensors


class CargoPoleSource:
    """Optional Hall input: real ADC, explicitly simulated readings, or disabled."""

    def __init__(self):
        self.pickup = None
        self.actual = None
        if cfg.HALL_MODE == "REAL":
            # This uses the uploaded GripperSensors implementation; ranging is
            # not needed for the Level 1 no-distance-sensor strategy.
            self.actual = GripperSensors(None, None, ADC(Pin(cfg.HALL_ADC_PIN)))

    def read_pole(self):
        if cfg.HALL_MODE == "REAL":
            return self.actual.read_pole()
        if cfg.HALL_MODE == "SIMULATED":
            rack = self.pickup[:-7] if self.pickup and self.pickup.endswith("_PICKUP") else self.pickup
            result = cfg.SIMULATED_HALL_RESULTS.get(rack, "DISTRACTOR")
            if result not in ("NORTH", "SOUTH", "DISTRACTOR"):
                raise ValueError("Invalid simulated Hall result: " + str(result))
            print("SIMULATED Hall", rack, "->", result)
            return result
        # This should not normally be called in DISABLED mode; main skips the
        # pickup instead of interpreting an unavailable sensor as real data.
        return "DISTRACTOR"



def validate_hall_mode():
    """Do not use unknown ADC thresholds or silently fabricate Hall results."""
    if cfg.HALL_MODE not in ("DISABLED", "SIMULATED", "REAL"):
        raise ValueError("Invalid HALL_MODE: " + str(cfg.HALL_MODE))
    if cfg.HALL_MODE == "REAL":
        if not (0 < cfg.HALL_THRESHOLD <= 65535):
            raise ValueError("HALL_THRESHOLD must be between 1 and 65535")

