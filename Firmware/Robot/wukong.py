"""WuKong packets from elecfreaks/pxt-wukong main.ts; no MakeCode runtime."""
from config import number, integer


class WuKong:
    SERVO_REGISTERS = (3, 4, 5, 6, 7, 8, 9, 16)

    def __init__(self, i2c):
        self.i2c = i2c

    def servo(self, channel, angle):
        integer(channel, 0, 7)
        if not 0 <= number(angle) <= 180:
            raise ValueError('Invalid servo command')
        self.i2c.write(0x10, bytes((self.SERVO_REGISTERS[channel], int(angle), 0, 0)))

    def motor(self, channel, speed):
        integer(channel, 0, 1)
        if not -100 <= number(speed) <= 100:
            raise ValueError('Invalid motor command')
        self.i2c.write(0x10, bytes((channel + 1, 2 if speed < 0 else 1, int(abs(speed)), 0)))
