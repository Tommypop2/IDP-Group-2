from machine import Pin, ADC
import time

# Two line sensors on ADC-capable pins
sensor_left = ADC(Pin(27))   # GP27 = ADC1
sensor_right = ADC(Pin(28))  # GP28 = ADC2

while True:
    # Raw 16-bit readings: 0 (0 V) to 65535 (3.3 V)
    left = sensor_left.read_u16()
    right = sensor_right.read_u16()
    print("GP27:", left, "| GP28:", right)

    time.sleep(0.1)

#Example code for light_sensor - GPIO 27 = Physical Pin 32, GPIO 28 = Physical Pin 34
