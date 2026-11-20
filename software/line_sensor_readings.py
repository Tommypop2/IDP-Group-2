from sensors import LineSensors
import config as cfg
from utime import sleep_ms
def main():
  sensors = LineSensors(cfg.IR_PINS)
  while True:
    readings = sensors.read()
    print(readings)
    sleep_ms(100)
if __name__ == "__main__":
  main()
