from machine import ADC, Pin
from utime import sleep_ms


def main():
    p = Pin(26, Pin.ANALOG)
    adc = ADC(p)
    while True:
        value = adc.read_u16()
        print("ADC Value:", value)
        sleep_ms(1000)


if __name__ == "__main__":
    main()
