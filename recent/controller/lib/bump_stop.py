# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Bump stop (guide 11): stop the wheels as soon as a bumper is hit, without
waiting for the PC. Pure logic, no hardware.
"""

MIN_RPM = 1.0    # wheel targets below this count as "stopped"


class BumpStop:
    """
    A hit while driving forward holds the wheels. They stay held until the
    robot is asked for anything but forward: a stop, a turn on the spot or
    driving backward.
    """

    def __init__(self):
        self.held = False

    def check(self, hits, target_left, target_right):
        """
        Call once per pass. ``hits`` is not 0 when a bumper was hit.
        Return True while the wheels must stand still.
        """
        forward = target_left + target_right > 2 * MIN_RPM
        if not forward:
            self.held = False
        elif hits:
            self.held = True
        return self.held
