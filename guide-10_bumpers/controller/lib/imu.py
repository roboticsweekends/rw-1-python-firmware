# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
GY-521 gyro driver (guide 9): z-axis turn rate and chip temperature from an
MPU-6050 or a common clone. From guide 10 it also keeps the accelerometer
reading, to compare bumps with the bumper switches. An I2C error marks the
reading as failed and never stops the wheel loop.
"""
import time

import busio

import link
import pins

I2C_FREQUENCY = 400_000
ADDRESSES = (0x68, 0x69)   # AD0 low, AD0 high
CHIPS = {                  # WHO_AM_I value: chip name (no spaces: it's sent in a TEXT frame)
    0x68: "MPU-6050",
    0x70: "MPU-6500",
    0x71: "MPU-9250",
    0x72: "clone-0x72",
    0x98: "clone-0x98",
}

WHO_AM_I = 0x75
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A              # low-pass filter setting (DLPF_CFG)
GYRO_CONFIG = 0x1B         # gyro range
ACCEL_CONFIG = 0x1C        # accelerometer range (guide 10)
DATA_START = 0x3B          # 14 bytes: accel x, y, z, temperature, gyro x, y, z

# Gyro ranges: (deg/s, GYRO_CONFIG range bits, counts per deg/s)
RANGES = ((250, 0, 131.0), (500, 1, 65.5), (1000, 2, 32.8), (2000, 3, 16.4))

# Accelerometer range (guide 10): +-8 g, so a hard bump doesn't clip.
# The low-pass filter set by GYRO_FILTER smooths the accelerometer too.
ACCEL_RANGE_BITS = 2       # 0: 2 g, 1: 4 g, 2: 8 g, 3: 16 g
COUNTS_PER_G = 4096.0      # at +-8 g

RESTART_AFTER = 5            # failed reads in a row before the bus is restarted
RESTART_GAP_NS = 1_000_000_000   # at most one bus restart per second
NS_PER_S = 1_000_000_000
UNITS_PER_DEG = 10_000       # the angle counts 0.0001 deg


def _signed(high, low):
    """Two bytes, high byte first, as a signed 16-bit number."""
    value = (high << 8) | low
    return value - 65536 if value > 32767 else value


def _range(dps):
    """(range bits, counts per deg/s) for the smallest range that covers dps."""
    for top, bits, counts in RANGES:
        if top >= dps:
            return bits, counts
    return RANGES[-1][1], RANGES[-1][2]


class Gyro:
    """
    Call read() once per pass: it adds the turn since the previous pass to
    ``angle`` (0.0001 deg, bias not removed), using the measured pass time.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.chip = None          # chip name, None if no sensor was found
        self.rate = 0.0           # deg/s, newest reading, bias not removed
        self.temperature = 0.0    # deg C
        self.accel_x = 0.0        # g, along the chip's x, y and z axes (guide 10)
        self.accel_y = 0.0
        self.accel_z = 0.0
        self.angle = 0            # 0.0001 deg, sum of rate * dt
        self.failed = False       # the newest read failed
        self.errors = 0           # failed reads since start-up
        self._i2c = None
        self._addr = None
        self._counts_per_dps = 65.5
        self._last_time = None    # time.monotonic_ns() of the previous read
        self._rest = 0.0          # fraction of an angle unit, kept for the next pass
        self._fails_in_row = 0
        self._last_restart = 0
        self._reg = bytearray(1)
        self._pair = bytearray(2)
        self._data = bytearray(14)

    @property
    def status(self):
        """Status bits for the telemetry (link.GYRO_FAILED, link.GYRO_MISSING)."""
        if self.chip is None:
            return link.GYRO_MISSING
        return link.GYRO_FAILED if self.failed else 0

    def start(self):
        """Find the sensor and set it up. Call once at start-up: it takes 0.2 s."""
        try:
            self._open_bus()
            self._addr = self._find()
            if self._addr is None:
                print("Gyro: no sensor at 0x68 or 0x69")
                return
            chip_id = self._read_reg(WHO_AM_I)
            self.chip = CHIPS.get(chip_id)
            if self.chip is None:
                print("Gyro: unknown chip, WHO_AM_I = {}".format(hex(chip_id)))
                return
            self._write(PWR_MGMT_1, 0x80)    # reset the chip
            time.sleep(0.1)
            self._wake_up()
            time.sleep(0.1)
        except (OSError, RuntimeError, ValueError) as error:
            # RuntimeError: no pull-ups on the bus, nothing connected
            print("Gyro: I2C error at start-up:", error)
            self.chip = None
            return
        print("Gyro: {} at {}".format(self.chip, hex(self._addr)))

    def apply_settings(self):
        """Write the range and filter settings to the chip (after a settings change too)."""
        bits, self._counts_per_dps = _range(self.cfg.gyro_range)
        if self.chip is None or self._i2c is None:
            return
        try:
            self._write(CONFIG, self.cfg.gyro_filter)
            self._write(GYRO_CONFIG, bits << 3)
            self._write(ACCEL_CONFIG, ACCEL_RANGE_BITS << 3)
        except OSError:
            self.failed = True

    def read(self):
        """Read the gyro once. Return True if the reading is new."""
        if self.chip is None:
            return False
        now = time.monotonic_ns()
        try:
            self._reg[0] = DATA_START
            self._i2c.writeto_then_readfrom(self._addr, self._reg, self._data)
        except (OSError, AttributeError):    # AttributeError: the bus is down
            self._read_failed(now)
            return False
        data = self._data
        self.rate = _signed(data[12], data[13]) / self._counts_per_dps
        self.accel_x = _signed(data[0], data[1]) / COUNTS_PER_G
        self.accel_y = _signed(data[2], data[3]) / COUNTS_PER_G
        self.accel_z = _signed(data[4], data[5]) / COUNTS_PER_G
        self.temperature = self._celsius(_signed(data[6], data[7]))
        self._add_turn(now)
        self.failed = False
        self._fails_in_row = 0
        return True

    def _add_turn(self, now):
        """Add rate * dt to the angle, dt measured since the previous read."""
        if self._last_time is not None:
            dt = (now - self._last_time) / NS_PER_S
            units = self.rate * dt * UNITS_PER_DEG + self._rest
            whole = int(units)
            self._rest = units - whole    # so rounding doesn't add up over time
            self.angle += whole
        self._last_time = now

    def _read_failed(self, now):
        # This pass's turn is lost, not added later: the Wi-Fi board uses the
        # encoders for this frame instead
        self._last_time = now
        self.failed = True
        self.errors += 1
        self._fails_in_row += 1
        if self._fails_in_row >= RESTART_AFTER and now - self._last_restart > RESTART_GAP_NS:
            self._last_restart = now
            self._restart_bus()

    def _restart_bus(self):
        """
        Start the I2C bus again after repeated errors: motor noise can hang
        it. No sleeps here, so the wheel loop keeps its timing.
        """
        try:
            if self._i2c:
                self._i2c.deinit()
            self._i2c = None
            self._open_bus()
            self._wake_up()
        except (OSError, RuntimeError, ValueError):
            # Free the pins, or the next restart can't open the bus again
            if self._i2c:
                try:
                    self._i2c.deinit()
                except (OSError, RuntimeError, ValueError):
                    pass
            self._i2c = None     # try again in a second

    def _open_bus(self):
        self._i2c = busio.I2C(pins.IMU_SCL, pins.IMU_SDA, frequency=I2C_FREQUENCY)
        if not self._i2c.try_lock():    # we are the only user of this bus
            raise OSError("I2C bus busy")

    def _find(self):
        found = self._i2c.scan()
        for addr in ADDRESSES:
            if addr in found:
                return addr
        return None

    def _wake_up(self):
        self._write(PWR_MGMT_1, 0x01)    # wake up, clock from the gyro
        self._write(SMPLRT_DIV, 0)       # new data every 1 ms
        self.apply_settings()

    def _celsius(self, raw):
        # Datasheet formulas: MPU-6050 and the MPU-6500 family differ
        if self.chip == "MPU-6050":
            return raw / 340 + 36.53
        return raw / 333.87 + 21.0

    def _write(self, reg, value):
        self._pair[0] = reg
        self._pair[1] = value
        self._i2c.writeto(self._addr, self._pair)

    def _read_reg(self, reg):
        self._reg[0] = reg
        self._i2c.writeto_then_readfrom(self._addr, self._reg, self._data, in_end=1)
        return self._data[0]
