# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Pre-flight check for the GY-521 gyro on the Maker port.

Lift the robot first. The script finds the sensor, prints the chip it found,
sets it up, then runs the 20 ms wheel loop for 10 seconds with one 14-byte
gyro read in every pass. At the end it prints how long the read and the whole
pass took, and the loop jitter.

The wheels stand still by default. Set TEST_RPM to 60 to run the same check
with the wheels turning, because motor noise is what usually upsets I2C.
"""
import time

import busio

import pins
from config import RobotConfig
from ticker import Ticker
from wheels import Wheels

TEST_RPM = 0.0         # wheel target during the test; 0 = wheels stand still
TEST_TIME = 10.0       # seconds
I2C_FREQUENCY = 400_000
NS_PER_MS = 1_000_000

ADDRESSES = (0x68, 0x69)   # AD0 low, AD0 high
CHIPS = {                  # WHO_AM_I value: chip name
    0x68: "MPU-6050",
    0x70: "MPU-6500",
    0x71: "MPU-9250",
    0x72: "MPU-6050 clone (0x72)",
    0x98: "MPU-6050 clone (0x98)",
}

# Registers that the MPU-6050 and the clones above share
WHO_AM_I = 0x75
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
DATA_START = 0x3B          # 14 bytes: accel x, y, z, temperature, gyro x, y, z
DLPF_42HZ = 3              # filter setting 3: about 42 Hz, 4.8 ms delay
RANGE_500 = 1              # +-500 deg/s
LSB_PER_DPS = 65.5         # gyro counts per deg/s at +-500 deg/s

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


def read_gyro_z(i2c, addr):
    """One burst read of all 14 data bytes. Return the raw gyro z value."""
    _reg[0] = DATA_START
    i2c.writeto_then_readfrom(addr, _reg, _data)
    raw = (_data[12] << 8) | _data[13]     # gyro z: bytes 12 and 13, high byte first
    return raw - 65536 if raw > 32767 else raw


def find_sensor(i2c):
    """Return the address the sensor answers on, or None."""
    found = i2c.scan()
    print("I2C devices found:", [hex(a) for a in found])
    for addr in ADDRESSES:
        if addr in found:
            return addr
    return None


def set_up(i2c, addr):
    """Reset the chip, wake it up and set the filter and gyro range."""
    write_reg(i2c, addr, PWR_MGMT_1, 0x80)      # reset
    time.sleep(0.1)
    write_reg(i2c, addr, PWR_MGMT_1, 0x01)      # wake up, clock from the gyro
    time.sleep(0.05)
    write_reg(i2c, addr, SMPLRT_DIV, 0)         # new data every 1 ms
    write_reg(i2c, addr, CONFIG, DLPF_42HZ)
    write_reg(i2c, addr, GYRO_CONFIG, RANGE_500 << 3)
    time.sleep(0.05)


def time_reads(i2c, addr, count=100):
    """Return the average time of one burst read in ms, from count reads in a row."""
    start = time.monotonic_ns()
    for _ in range(count):
        read_gyro_z(i2c, addr)
    return (time.monotonic_ns() - start) / count / NS_PER_MS


class LoopStats:
    """Timing of the loop test: longest read and pass, shortest and longest dt."""

    def __init__(self):
        self.passes = 0
        self.fails = 0           # gyro reads that raised an I2C error
        self.read_max = 0        # ns
        self.pass_max = 0        # ns
        self.dt_min = 1.0        # s
        self.dt_max = 0.0

    def add(self, dt, pass_ns, read_ns):
        self.passes += 1
        self.read_max = max(self.read_max, read_ns)
        self.pass_max = max(self.pass_max, pass_ns)
        self.dt_min = min(self.dt_min, dt)
        self.dt_max = max(self.dt_max, dt)

    def report(self, period_ms):
        print("Passes: {}, failed reads: {}".format(self.passes, self.fails))
        print("Gyro read in the loop, max: {:.2f} ms".format(self.read_max / NS_PER_MS))
        print("Pass time, max: {:.2f} ms of {} ms".format(self.pass_max / NS_PER_MS, period_ms))
        print("dt: min {:.2f} ms, max {:.2f} ms".format(self.dt_min * 1000, self.dt_max * 1000))


def loop_test(i2c, addr, wheels, period_ms):
    """Run the wheel loop with one gyro read per pass. Return a LoopStats."""
    ticker = Ticker(period_ms * NS_PER_MS)
    stats = LoopStats()
    rate = angle = 0.0          # deg/s and deg; bias not removed yet
    wheels.set_targets(TEST_RPM, TEST_RPM)
    ticker.wait()               # the first dt includes the set-up time
    end = time.monotonic_ns() + int(TEST_TIME * 1e9)
    while time.monotonic_ns() < end:
        dt = ticker.wait()
        start = time.monotonic_ns()
        wheels.update(dt)
        read_start = time.monotonic_ns()
        try:
            rate = read_gyro_z(i2c, addr) / LSB_PER_DPS
            angle += rate * dt   # measured dt, not the nominal 20 ms
        except OSError:
            stats.fails += 1
        done = time.monotonic_ns()
        stats.add(dt, done - start, done - read_start)
        if stats.passes % 50 == 0:
            print("rate: {:.2f} angle: {:.2f}".format(rate, angle))
    wheels.stop()
    print("Gyro angle after {} s, bias not removed: {:.2f} deg".format(TEST_TIME, angle))
    return stats


def main():
    cfg = RobotConfig()
    if not hasattr(pins, "IMU_SDA"):
        print("lib/pins.py on the board has no gyro pins: add the guide 9 IMU_SDA and IMU_SCL lines first")
        return
    print("I2C pins: SDA =", pins.IMU_SDA, " SCL =", pins.IMU_SCL)
    i2c = busio.I2C(pins.IMU_SCL, pins.IMU_SDA, frequency=I2C_FREQUENCY)
    while not i2c.try_lock():
        pass
    addr = find_sensor(i2c)
    if addr is None:
        print("No sensor at 0x68 or 0x69: check that the cable sits fully in both"
              " sockets, and that VCC, GND, SDA and SCL go to the same pins on the GY-521")
        return
    chip_id = read_reg(i2c, addr, WHO_AM_I)
    name = CHIPS.get(chip_id)
    print("Sensor at {}, WHO_AM_I = {}: {}".format(
        hex(addr), hex(chip_id), name or "unknown chip"))
    if name is None:
        print("The RW-1 driver doesn't know this chip ID, so it won't use the sensor")
        return
    set_up(i2c, addr)
    print("One 14-byte read: {:.3f} ms (average of 100)".format(time_reads(i2c, addr)))

    wheels = Wheels(cfg)
    try:
        stats = loop_test(i2c, addr, wheels, cfg.control_period_ms)
    finally:
        wheels.stop()
    stats.report(cfg.control_period_ms)
    if stats.fails > 0:
        print("Failed reads: shorten the cable and route it away from the motor wires")
    elif stats.pass_max / NS_PER_MS > cfg.control_period_ms / 2:
        print("Pass longer than half the period: check that I2C_FREQUENCY is 400_000")
    else:
        print("OK: the gyro read fits in the loop with room to spare")


main()
