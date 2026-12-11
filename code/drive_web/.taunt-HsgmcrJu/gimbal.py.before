"""PCA9685 pan/tilt control. Each command starts from the current PWM registers."""

import time

from smbus2 import SMBus


ADDRESS = 0x40
MODE1 = 0x00
PRESCALE = 0xFE
SERVO_PRESCALE = 121  # nominal 50 Hz with the board's 25 MHz oscillator
PAN_REG = 0x06 + 4 * 13
TILT_REG = PAN_REG + 4
STEP = 10


class NeedsCenter(Exception):
    """The controller doesn't currently hold a valid pair of servo pulses."""


def pulse(angle):
    return round(4096 * (0.5 + angle / 90) / 20)


def read_position(bus):
    mode = bus.read_byte_data(ADDRESS, MODE1)
    if mode & 0x10 or not mode & 0x20 or bus.read_byte_data(ADDRESS, PRESCALE) != SERVO_PRESCALE:
        raise NeedsCenter
    data = bus.read_i2c_block_data(ADDRESS, PAN_REG, 8)
    angles = []
    for offset, limit in ((0, 180), (4, 90)):
        on, high, low, off = data[offset:offset + 4]
        ticks = low | (off << 8)
        if on or high or not pulse(0) <= ticks <= pulse(limit):
            raise NeedsCenter
        angles.append(round((ticks * 20 / 4096 - 0.5) * 90))
    return tuple(angles)


def prepare_center(bus):
    mode = bus.read_byte_data(ADDRESS, MODE1)
    awake = (mode & ~0x90) | 0x20  # enable contiguous register transfers
    if bus.read_byte_data(ADDRESS, PRESCALE) != SERVO_PRESCALE:
        bus.write_byte_data(ADDRESS, MODE1, awake | 0x10)
        bus.write_byte_data(ADDRESS, PRESCALE, SERVO_PRESCALE)
    elif mode & 0x7F == awake:
        return
    bus.write_byte_data(ADDRESS, MODE1, awake)
    time.sleep(0.001)
    bus.write_byte_data(ADDRESS, MODE1, awake | 0x80)


def channel_bytes(angle):
    ticks = pulse(angle)
    return [0, 0, ticks & 0xFF, ticks >> 8]


def execute(action):
    with SMBus(1) as bus:
        if action == "center":
            prepare_center(bus)
            target = (90, 45)
            bus.write_i2c_block_data(ADDRESS, PAN_REG, channel_bytes(90) + channel_bytes(45))
        else:
            pan, tilt = read_position(bus)
            if action == "status":
                return pan, tilt
            if action in ("left", "right"):
                pan = min(180, max(0, pan + (STEP if action == "left" else -STEP)))
                bus.write_i2c_block_data(ADDRESS, PAN_REG, channel_bytes(pan))
            elif action in ("up", "down"):
                tilt = min(90, max(0, tilt + (STEP if action == "down" else -STEP)))
                bus.write_i2c_block_data(ADDRESS, TILT_REG, channel_bytes(tilt))
            else:
                raise ValueError("unknown gimbal action")
            target = (pan, tilt)
        actual = read_position(bus)
        if actual != target:
            raise OSError(f"PWM readback {actual} differs from requested {target}")
        return actual
