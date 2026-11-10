"""Amber warning lamp and north/south package indicators."""

from machine import Pin
from config import PINS


class Indicators:
    def __init__(self):
        pass

    def set_polarity(self, pole):
        pass

    def update(self):
        """Update flashing lights without blocking the main loop."""
        pass

    def all_off(self):
        pass
