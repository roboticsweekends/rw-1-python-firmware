# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Encoder, gyro and fused heading, gyro bias and slip flag (guide 9).
Pure math, so it also runs on a PC. Degrees and deg/s, counter-clockwise +.
"""

SLIP_HOLD = 0.3        # s the slip flag stays up after the gap is small again
STRAIGHT_RATE = 10.0   # deg/s: a slower encoder turn rate counts as driving straight


class BiasWindow:
    """
    The gyro rate averaged over a standstill, and its spread: a large spread
    means the robot moved, so the window is thrown away.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.time = 0.0      # s collected
        self._ref = None     # first rate of the window
        self._sum = 0.0      # sum of (rate - ref) * dt
        self._sum_sq = 0.0   # sum of (rate - ref)^2 * dt

    def add(self, rate, dt):
        # Sums are taken around the first rate: the board's floats have only
        # about 6 digits, too few for sums of 20 deg/s squared
        if self._ref is None:
            self._ref = rate
        diff = rate - self._ref
        self.time += dt
        self._sum += diff * dt
        self._sum_sq += diff * diff * dt

    def mean(self):
        return self._ref + self._sum / self.time

    def spread(self):
        """Standard deviation of the rate in the window, deg/s."""
        offset = self._sum / self.time
        return max(0.0, self._sum_sq / self.time - offset * offset) ** 0.5


class HeadingFilter:
    """
    Three headings from the same data: encoders only, gyro with the standstill
    bias, and fused (gyro with the bias also corrected while driving straight).
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.window = BiasWindow()
        self.bias_still = cfg.gyro_bias   # deg/s, from standstill windows
        self.bias = cfg.gyro_bias         # deg/s, also corrected while driving
        self.ready = False    # a standstill window was accepted since start-up
        self.rate = 0.0       # gyro turn rate minus the bias, deg/s
        self.enc_rate = 0.0   # encoder turn rate, deg/s
        self.slip = False
        self._slip_left = 0.0
        self.reset_heading()

    def reset_heading(self):
        self.heading_enc = 0.0
        self.heading_gyro = 0.0
        self.heading_fused = 0.0

    def update(self, d_gyro, d_enc, dt, still, gyro_ok):
        """
        Use one telemetry frame: the gyro and encoder turns since the last one (deg),
        its dt (s), whether the wheels stand still and whether the gyro read is valid.
        """
        self.heading_enc += d_enc
        self.enc_rate = d_enc / dt
        if not gyro_ok:
            # No gyro reading: follow the encoders and learn nothing; the
            # slip flag still runs out, so it doesn't stick while reads fail
            self.window.reset()
            self._slip_left = max(0.0, self._slip_left - dt)
            self.slip = self._slip_left > 0.0
            self._follow_encoders(d_enc)
            return
        raw_rate = d_gyro / dt
        self._check_slip(raw_rate - self.bias, dt)
        self._learn_bias(raw_rate, dt, still)
        self.rate = raw_rate - self.bias
        if not self.ready:
            # Until the bias is known, a gyro heading would drift by up to
            # 20 deg/s (MPU-6050 datasheet), so follow the encoders
            self._follow_encoders(d_enc)
            return
        self.heading_gyro += d_gyro - self.bias_still * dt
        self.heading_fused += d_gyro - self.bias * dt

    def _follow_encoders(self, d_enc):
        self.heading_gyro += d_enc
        self.heading_fused += d_enc

    def _check_slip(self, rate, dt):
        """Raise the slip flag when the gyro and the encoders disagree on the turn rate."""
        if not self.ready:
            return    # until the bias is known, the gap means nothing
        if abs(rate - self.enc_rate) > self.cfg.slip_threshold:
            self._slip_left = SLIP_HOLD
        else:
            self._slip_left = max(0.0, self._slip_left - dt)
        self.slip = self._slip_left > 0.0

    def _learn_bias(self, raw_rate, dt, still):
        """Correct the bias at standstill, and slowly while driving straight."""
        if still and not self.slip:
            self._add_to_window(raw_rate, dt)
            return
        self.window.reset()
        if self.ready and not self.slip and abs(self.enc_rate) < STRAIGHT_RATE:
            # Driving straight: the encoders are right, so the gap between
            # the two turn rates is bias. In turns the gap also holds the
            # track width and gyro scale errors, so turns are left out.
            gap = raw_rate - self.bias - self.enc_rate
            self.bias += gap * min(1.0, dt / self.cfg.bias_tau)

    def _add_to_window(self, raw_rate, dt):
        window = self.window
        window.add(raw_rate, dt)
        if window.time < self.cfg.bias_window:
            return
        if window.spread() <= self.cfg.bias_spread:
            self.bias = window.mean()
            self.bias_still = self.bias
            self.ready = True
        window.reset()


def corrected_scale(scale, gyro_turn, true_turn):
    """The gyro_scale that makes the gyro report the true turn (deg)."""
    return scale * true_turn / gyro_turn
