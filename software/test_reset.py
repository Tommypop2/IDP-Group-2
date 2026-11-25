from config import CARGO_RED_LED_PIN
from led import LEDBlinker
from reset_handler import ResetHandler
from utime import sleep_ms, ticks_ms
from machine import Pin
def main():
  red_led = Pin(CARGO_RED_LED_PIN, Pin.OUT, value=0)
  blinker = LEDBlinker(Pin(14, Pin.OUT), 1)

  if ResetHandler().in_reset_state():
          red_led.on()
          while True:
              sleep_ms(20)
  print("Blinking LED")
  while True:
      blinker.update(ticks_ms())
      sleep_ms(20)

if __name__ == "__main__":
  main()