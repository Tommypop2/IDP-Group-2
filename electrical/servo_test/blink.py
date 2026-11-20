from machine import Pin
from utime import sleep

yellow = Pin(14, Pin.OUT)
green = Pin(17, Pin.OUT)
red = Pin(16, Pin.OUT)

print("LED starts flashing...")
while True:
    try:
        yellow.toggle()
        green.toggle()
        red.toggle()
        sleep(1) # sleep 1sec
    except KeyboardInterrupt:
        break
yellow.off()
green.off()
red.off()

print("Finished.")
