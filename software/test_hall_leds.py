"""Stationary bench test for the Hall sensor and cargo LEDs."""

from machine import ADC, Pin
from utime import sleep_ms

import config as cfg
from sensors import GripperSensors


def main():
    red_led = Pin(cfg.CARGO_RED_LED_PIN, Pin.OUT, value=0)
    green_led = Pin(cfg.CARGO_GREEN_LED_PIN, Pin.OUT, value=0)
    # The constructor takes 100 no-magnet samples and prints their average.
    sensors = GripperSensors(None, None, ADC(Pin(cfg.HALL_ADC_PIN)))
    print("基线采样完成，可以放货物测试。按 Ctrl+C 结束。")

    last_pole = None
    try:
        while True:
            pole = sensors.read_pole()
            if pole != last_pole:
                red_led.value(pole == "NORTH")
                green_led.value(pole == "SOUTH")
                print("Hall:", pole)
                last_pole = pole
            sleep_ms(100)
    finally:
        red_led.off()
        green_led.off()


if __name__ == "__main__":
    main()
