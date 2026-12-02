from machine import Pin
from utime import sleep

leds = [(gpio, Pin(gpio, Pin.OUT, value=0)) for gpio in (14, 16, 12)]

for gpio, led in leds:
    print("GP%d on for 2 seconds" % gpio)
    led.on()
    sleep(2)
    led.off()
