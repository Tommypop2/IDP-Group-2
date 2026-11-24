from machine import Pin
from utime import sleep_ms


class IRSensor:
    def __init__(self, pin):
        self.pin = Pin(pin, Pin.IN)

    def is_signal_detected(self):
        return bool(self.pin.value())


def main():
    # Example usage of the IRSensor class
    ir_sensor = IRSensor(15)  # Assuming the IR sensor is connected to pin 15

    while True:
        if ir_sensor.is_signal_detected():
            print("IR signal detected!")
        else:
            print("No IR signal.")
        sleep_ms(200)


if __name__ == "__main__":
    main()
