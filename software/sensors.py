"""四个数字 IR 传感器：白线为 1、黑底为 0。"""
from typing import Literal

from machine import Pin
from utime import ticks_ms, ticks_diff


class LineSensors:
    def __init__(self, pins):
        # 顺序固定为 [最左, 中左, 中右, 最右]。
        self.sensors = []
        for pin in pins:
            self.sensors.append(Pin(pin, Pin.IN))

        # 每 100 ms 保存一组，最多保留最近 30 组（约 3 秒）。
        # history 只放在内存里，Pico 重启后会消失。
        self.history = []
        self.last_log_time = ticks_ms()
        self.last_white_direction = None

    def read(self):
        # 所有导航判断只需要这组 values，不再额外重复读取。
        values: list[Literal[0,1]] = []
        for sensor in self.sensors:
            values.append(sensor.value())

        # 额外记录最近一次白线更靠近哪边，方便之后调试转弯。
        # 全黑和左右对称的读数不会覆盖原来的方向。
        left_score = 3 * values[0] + values[1]
        right_score = values[2] + 3 * values[3]
        if left_score > right_score:
            self.last_white_direction = "LEFT"
        elif right_score > left_score:
            self.last_white_direction = "RIGHT"

        now = ticks_ms()
        if ticks_diff(now, self.last_log_time) >= 100:
            self.history.append(values[:])
            if len(self.history) > 30:
                self.history.pop(0)
            self.last_log_time = now
            print("IR:", values)
        return values
    def bits(self):
        """Current sensor readings as a 4-bit string"""
        return "".join(str(v) for v in self.read())
