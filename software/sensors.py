"""Read four digital IR line sensors: white = 1, black = 0."""

from machine import Pin


class LineSensors:
    def __init__(self, pins):
        # Pin order matches the sensor positions, from left to right.
        self.sensors = []
        for pin in pins:
            sensor = Pin(pin, Pin.IN) if pin != -1 else None
            self.sensors.append(sensor)

    def read(self):
        # Read a 0 or 1 from each sensor and return all four values.
        # Example: [0, 1, 1, 0] means the two middle sensors see white.
        values = []
        for sensor in self.sensors:
            value = sensor.value() if sensor is not None else 0
            values.append(value)
        return values

