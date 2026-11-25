from machine import Pin, ADC
from utime import sleep_ms


class IRSensor:
    def __init__(self, pin):
        self.pin = Pin(pin, Pin.IN)
        self.adc = ADC(self.pin)

    def is_signal_detected(self):
        v = (
            65535 - self.adc.read_u16()
        )  # Read the ADC value to update the pin state (subtracts from 65535 bc the sensor seems to be active low)
        return True if v > 45000 else False


# Only runs if file is executed directly :)
def main():
    # Example usage of the IRSensor class
    ir_sensor = IRSensor(26)  # Assuming the IR sensor is connected to pin 15

    while True:
        print("IR Sensor Value:", ir_sensor.is_signal_detected())
        sleep_ms(200)


if __name__ == "__main__":
    main()
