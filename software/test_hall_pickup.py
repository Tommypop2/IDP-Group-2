"""Stationary Hall pickup test. Run main() with the magnet clear at startup."""

from machine import ADC, Pin
from utime import sleep_ms, ticks_diff, ticks_ms

import config as cfg
from sensors import GripperSensors


def main():
    red_led = Pin(cfg.CARGO_RED_LED_PIN, Pin.OUT, value=0)
    green_led = Pin(cfg.CARGO_GREEN_LED_PIN, Pin.OUT, value=0)
    sensors = GripperSensors(None, None, ADC(Pin(cfg.HALL_ADC_PIN)))
    print("Present a known pole to the sensor. Press Ctrl+C to stop.")
    try:
        while True:
            started = ticks_ms()
            pole = "DISTRACTOR"
            adc_value = sensors.hall_baseline
            while ticks_diff(ticks_ms(), started) < cfg.HALL_READ_DELAY_MS:
                adc_value = sensors.read_hall()
                pole = sensors.read_pole(adc_value)
                if pole != "DISTRACTOR":
                    break
                sleep_ms(cfg.HALL_SAMPLE_INTERVAL_MS)

            red_led.value(pole == "NORTH")
            green_led.value(pole == "SOUTH")
            print("Hall:", pole, "ADC:", adc_value, "baseline:", sensors.hall_baseline,
                  "delta:", adc_value - sensors.hall_baseline)
            remaining = cfg.HALL_READ_DELAY_MS - ticks_diff(ticks_ms(), started)
            if remaining > 0:
                sleep_ms(remaining)
    finally:
        red_led.off()
        green_led.off()


if __name__ == "__main__":
    main()
