"""Serial angle controls shared by the two stationary servo tests."""

from utime import sleep_ms


NEUTRAL_ANGLE = 135


def calibrate(name, move_to, update):
    angle = NEUTRAL_ANGLE
    move_to(angle)
    print("Enter 0-270, a step like +5 or -5, Enter to show the angle, or q to quit.")
    while True:
        while not update():
            sleep_ms(20)
        print("{} command: {} deg".format(name, angle))
        command = input(name + "> ").strip()
        if command.lower() == "q":
            return
        if not command:
            continue
        try:
            target = int(command)
        except ValueError:
            print("Enter a whole number.")
            continue
        if command[0] in ("+", "-"):
            target += angle
        if not 0 <= target <= 270:
            print("Target is outside 0-270 deg.")
            continue
        angle = target
        move_to(angle)
