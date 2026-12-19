# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
PI controller with feedforward. Pure logic, no hardware.

RW-1 uses one per wheel to hold the wheel speed:

    output = feedforward + Kp * error + Ki * integral(error)
"""


class PID:
    """
    PI controller with feedforward, output limits and integral anti-windup.
    """

    def __init__(self, kp, ki, out_min, out_max):
        self._kp = float(kp)
        self._ki = float(ki)
        self._out_min = float(out_min)
        self._out_max = float(out_max)
        self._integral = 0.0

    def reset(self):
        """Forget the integral, so the next start is clean."""
        self._integral = 0.0

    def update(self, setpoint, measurement, dt, feedforward=0.0):
        """
        Compute the control output.
        """
        error = setpoint - measurement
        integral = self._integral + error * dt
        out = feedforward + self._kp * error + self._ki * integral

        # Anti-windup: when the output is already at a limit, don't let the
        # integral push it further.
        pushing_up = out > self._out_max and error > 0
        pushing_down = out < self._out_min and error < 0
        if not (pushing_up or pushing_down):
            self._integral = integral

        return max(self._out_min, min(self._out_max, out))
