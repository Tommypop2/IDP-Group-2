"""VL53L0X ToF distance sensor (I2C, address 0x29) test for Raspberry Pi Pico.

Uses the driver in software/libs/VL53L0X.

Wiring (sensor -> Pico):
    VIN/VCC -> 3V3 (pin 36)
    GND     -> GND (pin 38)
    SDA     -> GP8 (pin 11)
    SCL     -> GP9 (pin 12)
    (XSHUT / GPIO1 not needed)

On the Pico, copy VL53L0X.py to /libs/VL53L0X/VL53L0X.py (or the Pico root).
"""
import sys
sys.path.append("/libs/VL53L0X")

from machine import I2C, Pin
from utime import sleep_ms

from VL53L0X import VL53L0X

SDA_PIN = 8
SCL_PIN = 9
ADDR = 0x29  # default VL53L0X address

i2c = I2C(0, sda=Pin(SDA_PIN), scl=Pin(SCL_PIN), freq=100_000)

found = i2c.scan()
print("I2C devices found:", [hex(a) for a in found])
if ADDR not in found:
    raise SystemExit("Sensor not found at 0x29 - check wiring and power.")

tof = VL53L0X(i2c, ADDR)
tof.init()
tof.start()  # continuous ranging

while True:
    try:
        print("Distance: {} mm".format(tof.read()))
    except OSError as e:
        print("I2C error:", e)
    except RuntimeError as e:  # drivmmer TimeoutError
        print("Timeout:", e)
    sleep_ms(100)
