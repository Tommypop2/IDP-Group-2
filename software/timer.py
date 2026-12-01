from utime import ticks_ms


class Timer:
    duration: int
    remaining: int
    time_of_last_write: int
    dev_mode: bool = False  # Set to True to disable timer countdown for development

    def __init__(self, duration: int, cold_boot: bool = False):
        self.duration = duration
        self.remaining = duration
        self.time_of_last_write = ticks_ms()
        # Read remaining time from flash on warm boot, in case we were reset mid-timer
        # If cold boot, write the full duration to flash (resets the timer)
        if cold_boot:
            self.__write_remaining(self.remaining)
        else:
            self.read_remaining()

    def __write_remaining(self, remaining: int):
        with open("remaining.txt", "w") as f:
            f.write(str(remaining))
        self.time_of_last_write = ticks_ms()
        return remaining

    def read_remaining(self):
        try:
            with open("remaining.txt", "r") as f:
                self.remaining = int(f.read())
        except Exception:
            # No remaining file, set to full duration
            self.remaining = self.duration
            self.__write_remaining(self.remaining)

    def write_remaining(self):
        # Don't write if we've written in the last 2s
        if ticks_ms() - self.time_of_last_write < 2000:
            return self.remaining
        return self.__write_remaining(self.remaining)

    def update(self):
        # In dev mode, we don't want to wait for the timer to run out, so just return a large number
        if self.dev_mode:
            return 10000000
        return self.write_remaining()
