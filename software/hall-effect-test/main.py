from machine import ADC, Pin
from utime import sleep_ms

HALL_PIN = 28  # GP28 = ADC2 (physical pin 34)
THRESHOLD = 3000  # change from baseline (out of 65535) that counts as a magnet
SAMPLES = 20


def read_avg(adc, n=SAMPLES):
    total = 0
    for _ in range(n):
        total += adc.read_u16()
        sleep_ms(2)
    return total // n


def main():
    adc = ADC(Pin(HALL_PIN))

    # Calibrate with no magnet nearby
    print("Calibrating - keep magnets away...")
    sleep_ms(1000)
    baseline = read_avg(adc, 100)
    print("Baseline:", baseline)

    while True:
        value = read_avg(adc)
        delta = value - baseline
        detected = abs(delta) > THRESHOLD
        # Sign of delta shows magnet polarity (which pole faces the sensor)
        print(
            "ADC:", value,
            "| delta:", delta,
            f"| MAGNET {"NORTH" if delta > 0 else "SOUTH"}" if detected else "| -",
        )
        sleep_ms(100)


if __name__ == "__main__":
    main()
