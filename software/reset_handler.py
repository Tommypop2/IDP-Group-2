import machine

RUN_OCCURED_SCRATCH_BITS = 0x11111111
POWMAN_CHIP_RESET_ADDR = 0x4010002C
POWMAN_SCRATCH0_ADDR = 0x401000B0
# Initial power on reset (cold-boot)
HAD_POR = 1 << 16
# Chip reset due to run pin being pulled low (our button)
HAD_RUN = 1 << 18


class ResetHandler:
    def __init__(self):
        pass

    def reset_reason_bits(self):
        return machine.mem32[POWMAN_CHIP_RESET_ADDR]

    def is_run_reset(self):
        # Checks if run pin was pulled low and the reset wasn't a power-on reset
        return (self.reset_reason_bits() & HAD_RUN) and not (
            self.reset_reason_bits() & HAD_POR
        )

    def is_cold_boot(self):
        # Checks if the reset was a power-on reset (cold boot)
        return self.reset_reason_bits() & HAD_POR

    def set_run_occurred(self):
        # Set double tap bit
        machine.mem32[POWMAN_CHIP_RESET_ADDR] = 0x5AFE0001

    def clear_run_occured(self):
        # Clear double tap bit
        machine.mem32[POWMAN_CHIP_RESET_ADDR] = 0x5AFE0000

    def get_run_occurred(self):
        # Check if double tap bit is set
        return machine.mem32[POWMAN_CHIP_RESET_ADDR] & 0b01

    def in_reset_state(self):
        # In reset state if run hasn't yet occured and in reset due to run pin
        if (not self.get_run_occurred()) and self.is_run_reset():
            self.set_run_occurred()
            return True
        # Otherwise, if a run reset has already occured, clear it and return that we're not in a reset state
        if self.is_run_reset():
            self.clear_run_occured()
            return False
        # This is only true when self.is_run_reset is falsy so we should proceed as normal
        return False
