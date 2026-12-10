# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Robot pose (guide 9): x, y and heading from the wheel encoders and the
gyro, updated on every telemetry frame from the controller board.

Pure math with no CircuitPython modules, so it also runs on a PC (see sim/).
"""
import math

from heading_filter import HeadingFilter

GYRO_UNIT = 0.0001       # deg per count of the controller board's gyro angle
ANGLE_MODULUS = 1 << 32  # the gyro angle is an int32 that wraps around
MS_MODULUS = 1 << 16     # the telemetry time is a 16-bit ms counter
MAX_DT = 0.5             # s; a longer gap between frames: start over
MAX_STEP = 0.2           # m per frame; a bigger jump: the controller board restarted
MIN_TARGET_RPM = 1.0     # smaller wheel targets mean stop (wheels.MIN_RPM)
STILL_RPM = 0.5          # both wheels slower than this: not turning

ENCODER, GYRO, FUSED = 0, 1, 2   # values of the heading_source setting
BIAS_SETTLING = 4    # gyro status bit added here: no standstill bias yet


def wrap_diff(new, old, modulus):
    """new - old for a counter that wraps around at modulus."""
    diff = (new - old) % modulus
    if diff >= modulus // 2:
        diff -= modulus
    return diff


class Pose:
    """
    x and y in meters and heading in degrees, counter-clockwise positive,
    from where reset() was called. The heading_source setting picks which
    heading moves x and y; all three are kept in ``pose.filter``.

    :param cfg: RobotConfig of the Wi-Fi board.
    :param controller: controller.Controller. Call update() after each
        telemetry frame (controller.on_telemetry = pose.update).
    """

    def __init__(self, cfg, controller):
        self.cfg = cfg
        self.controller = controller
        self.filter = HeadingFilter(cfg)
        self._last = None    # previous frame: (ms, pos_left, pos_right, gyro_angle)
        self.reset()

    def reset(self):
        """Start again from x = y = 0 and heading 0."""
        self.x = 0.0
        self.y = 0.0
        self.filter.reset_heading()

    @property
    def gyro_status(self):
        """The controller board's gyro status bits, plus BIAS_SETTLING."""
        settling = 0 if self.filter.ready else BIAS_SETTLING
        return self.controller.gyro_status | settling

    @property
    def heading(self):
        """The heading picked by the heading_source setting, deg."""
        source = self.cfg.heading_source
        if source == ENCODER:
            return self.filter.heading_enc
        if source == GYRO:
            return self.filter.heading_gyro
        return self.filter.heading_fused

    def update(self):
        """Move the pose by what changed since the previous telemetry frame."""
        ctrl = self.controller
        frame = (ctrl.ms, ctrl.pos_left, ctrl.pos_right, ctrl.gyro_angle)
        last, self._last = self._last, frame
        ticks = ctrl.param("ticks_per_rev")
        if last is None or not ticks:
            return
        dt = ((frame[0] - last[0]) % MS_MODULUS) / 1000
        s_left, s_right = self._wheel_steps(frame, last, ticks)
        if not 0 < dt <= MAX_DT or max(abs(s_left), abs(s_right)) > MAX_STEP:
            return    # a gap or a restart: this frame is the new start
        d_enc = math.degrees((s_right - s_left) / self.cfg.track_width)
        heading_before = self.heading
        self.filter.update(self._gyro_step(frame, last), d_enc, dt,
                           self._still(), ctrl.gyro_status == 0)
        self._move((s_left + s_right) / 2, (heading_before + self.heading) / 2)

    def _wheel_steps(self, frame, last, ticks):
        """Meters each wheel rolled since the previous frame."""
        per_tick = math.pi * self.cfg.wheel_diameter / ticks
        return (frame[1] - last[1]) * per_tick, (frame[2] - last[2]) * per_tick

    def _gyro_step(self, frame, last):
        """Gyro turn since the previous frame, deg, with sign and scale applied."""
        counts = wrap_diff(frame[3], last[3], ANGLE_MODULUS)
        sign = -1 if self.cfg.gyro_sign < 0 else 1
        return counts * GYRO_UNIT * sign * self.cfg.gyro_scale

    def _still(self):
        """True when the wheels should stand still and do."""
        c = self.controller
        return (abs(c.target_left) < MIN_TARGET_RPM and abs(c.target_right) < MIN_TARGET_RPM
                and abs(c.rpm_left) < STILL_RPM and abs(c.rpm_right) < STILL_RPM)

    def _move(self, distance, heading):
        """Move x and y by distance along heading (deg, the middle of this step)."""
        angle = math.radians(heading)
        self.x += distance * math.cos(angle)
        self.y += distance * math.sin(angle)
