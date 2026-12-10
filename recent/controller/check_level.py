# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Check that the GY-521 lies flat on the robot, with its accelerometer.

A still accelerometer measures gravity: about 1 g, pointing up. If the module
lies flat, all of it shows on the z axis. If it's tilted, part of it shows on
x and y, and the tilt angle follows from how much.

The floor may not be level either. So the script measures twice: once as the
robot stands, and once after you lift it, turn it by 180 degrees and put it
back on the same spot. The
floor's slope flips sign between the two in the module's axes, the module's own
tilt doesn't, so the average of the two is the module's tilt on the robot and
half the difference is the floor's slope.

Run it from Thonny with the robot on the floor, switched on, and the controller
board plugged into the PC. The wheels don't move.
"""
import math
import time

import busio

import pins

I2C_FREQUENCY = 400_000
ADDRESSES = (0x68, 0x69)   # AD0 low, AD0 high
CHIPS = (0x68, 0x70, 0x71, 0x72, 0x98)   # WHO_AM_I values the RW-1 driver knows

WHO_AM_I = 0x75
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
ACCEL_CONFIG = 0x1C
DATA_START = 0x3B          # 14 bytes: accel x, y, z, temperature, gyro x, y, z
DLPF_20HZ = 4              # the robot's filter setting: about 20 Hz
RANGE_2G = 0               # +-2 g
LSB_PER_G = 16384.0        # accel counts per g at +-2 g

SAMPLES = 200              # 200 reads, 5 ms apart: 1 s per measurement
GAP_S = 0.005
TILT_OK = 3.0              # deg: below this, the module lies flat enough
TILT_BAD = 6.0             # deg: above this, remount the module

_reg = bytearray(1)
_one = bytearray(1)
_pair = bytearray(2)
_data = bytearray(14)


def write_reg(i2c, addr, reg, value):
    _pair[0] = reg
    _pair[1] = value
    i2c.writeto(addr, _pair)


def read_reg(i2c, addr, reg):
    _reg[0] = reg
    i2c.writeto_then_readfrom(addr, _reg, _one)
    return _one[0]


def signed(high, low):
    value = (high << 8) | low
    return value - 65536 if value > 32767 else value


def read_accel(i2c, addr):
    """One burst read. Return the acceleration (x, y, z) in g."""
    _reg[0] = DATA_START
    i2c.writeto_then_readfrom(addr, _reg, _data)
    return tuple(signed(_data[i], _data[i + 1]) / LSB_PER_G for i in (0, 2, 4))


def average_accel(i2c, addr):
    """Average SAMPLES readings, so the noise and small vibrations cancel out."""
    sx = sy = sz = 0.0
    for _ in range(SAMPLES):
        x, y, z = read_accel(i2c, addr)
        sx += x
        sy += y
        sz += z
        time.sleep(GAP_S)
    return sx / SAMPLES, sy / SAMPLES, sz / SAMPLES


def tilt_deg(x, y, z):
    """Angle between the module's z axis and straight up, in degrees."""
    return math.degrees(math.atan2(math.sqrt(x * x + y * y), z))


def tilt_xy(x, y):
    """Tilt around each axis, in degrees: how far x and y point up or down."""
    return math.degrees(math.asin(max(-1.0, min(1.0, x)))), math.degrees(math.asin(max(-1.0, min(1.0, y))))


def show(label, a):
    x, y, z = a
    print("{}: x {:+.3f} g, y {:+.3f} g, z {:+.3f} g, total {:.3f} g, tilt {:.1f} deg".format(
        label, x, y, z, math.sqrt(x * x + y * y + z * z), tilt_deg(x, y, z)))


def set_up(i2c, addr):
    write_reg(i2c, addr, PWR_MGMT_1, 0x80)      # reset
    time.sleep(0.1)
    write_reg(i2c, addr, PWR_MGMT_1, 0x01)      # wake up, clock from the gyro
    time.sleep(0.05)
    write_reg(i2c, addr, SMPLRT_DIV, 0)
    write_reg(i2c, addr, CONFIG, DLPF_20HZ)
    write_reg(i2c, addr, ACCEL_CONFIG, RANGE_2G << 3)
    time.sleep(0.1)


def open_sensor():
    """Return (i2c, addr), or None with a message if there's no known sensor."""
    if not hasattr(pins, "IMU_SDA"):
        print("lib/pins.py on the board has no gyro pins: add the guide 9 lines first")
        return None
    i2c = busio.I2C(pins.IMU_SCL, pins.IMU_SDA, frequency=I2C_FREQUENCY)
    while not i2c.try_lock():
        pass
    found = i2c.scan()
    addr = None
    for candidate in ADDRESSES:
        if candidate in found:
            addr = candidate
            break
    if addr is None:
        print("No sensor at 0x68 or 0x69: run check_imu.py first")
        return None
    if read_reg(i2c, addr, WHO_AM_I) not in CHIPS:
        print("Unknown chip: run check_imu.py first")
        return None
    set_up(i2c, addr)
    return i2c, addr


def report(first, second):
    """Split the two measurements into the module's tilt and the floor's slope."""
    # Scale by the measured total: the chip's own gain and z offset can make
    # it read a little more or less than 1 g, and the tilt is a ratio
    g = (math.sqrt(sum(v * v for v in first)) + math.sqrt(sum(v * v for v in second))) / 2
    mx, my = (first[0] + second[0]) / 2 / g, (first[1] + second[1]) / 2 / g
    fx, fy = (first[0] - second[0]) / 2 / g, (first[1] - second[1]) / 2 / g
    module = tilt_deg(mx, my, math.sqrt(max(0.0, 1.0 - mx * mx - my * my)))
    floor = tilt_deg(fx, fy, math.sqrt(max(0.0, 1.0 - fx * fx - fy * fy)))
    ax, ay = tilt_xy(mx, my)
    print()
    print("Floor slope: {:.1f} deg".format(floor))
    print("Module tilt on the robot: {:.1f} deg (x axis {:+.1f} deg up, y axis {:+.1f} deg up)".format(
        module, ax, ay))
    seen = math.cos(math.radians(module)) * 100
    print("The gyro sees {:.2f}% of each turn ({:.2f} deg missing on a full turn)".format(
        seen, 360 * (1 - seen / 100)))
    if module < TILT_OK:
        print("OK: the module lies flat. Part of what's left can be the chip's own"
              " offset (up to 0.05 g on x and y, about 3 deg)")
    elif module < TILT_BAD:
        print("Fair: the module is a little tilted. Check that it sits flat in the"
              " holder frame and the header doesn't lift one side")
    else:
        print("Tilted: remount the module flat before you calibrate the gyro scale")


def main():
    opened = open_sensor()
    if opened is None:
        return
    i2c, addr = opened
    print("Keep the robot still. Measuring...")
    first = average_accel(i2c, addr)
    show("As it stands", first)
    input("Lift the robot, turn it by 180 degrees, put it back on the same spot, then press Enter")
    print("Measuring...")
    second = average_accel(i2c, addr)
    show("Turned round", second)
    report(first, second)


main()
