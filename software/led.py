from machine import Pin


class LEDBlinker:
    pin: Pin
    blink_frequency: float
    last_toggle: int

    def __init__(self, pin: Pin, freq: int) -> None:
        self.pin = pin
        self.blink_frequency = freq
        self.last_toggle = 0

    def blink_period(self):
        return 1 / self.blink_frequency

    def blink_delay(self):
        return self.blink_period() / 2

    def update(self, time: int):
        """Toggle the LED if enough time has elapsed"""
        if time - self.last_toggle < (self.blink_delay() * 1000):
            return
        self.pin.toggle()
        self.last_toggle = time
