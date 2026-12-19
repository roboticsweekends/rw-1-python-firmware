# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
The three bumper switches (guide 10), read with CircuitPython's keypad
module. keypad scans the pins in the background every 20 ms, longer than
the switch bounce, so one press gives one event.

Each switch connects its pin to ground when its bumper is pressed, and the
pin's internal pull-up holds it high while the bumper is free.
"""
import keypad

import pins

SCAN_INTERVAL_S = 0.02     # 20 ms: longer than the bounce of most switches

# Bit of each bumper in the ``state`` and ``hits`` values
LEFT = 1
CENTER = 2
RIGHT = 4
BITS = (LEFT, CENTER, RIGHT)     # in the order of the pins below
NAMES = ("left", "center", "right")


class Bumpers:
    """
    Call update() once per pass. ``state`` has a bit set for each bumper
    pressed now; ``hits`` also keeps the bumpers pressed since the last
    take_hits(), so a short tap between two reports isn't lost.
    """

    def __init__(self):
        self.keys = keypad.Keys(
            (pins.BUMPER_LEFT, pins.BUMPER_CENTER, pins.BUMPER_RIGHT),
            value_when_pressed=False,     # pressed = pin pulled low
            pull=True,                    # turn on the internal pull-ups
            interval=SCAN_INTERVAL_S)
        self.state = 0
        self.hits = 0
        self._event = keypad.Event()      # reused, so update() allocates nothing

    def update(self):
        """Read the press and release events queued since the last call."""
        while self.keys.events.get_into(self._event):
            bit = BITS[self._event.key_number]
            if self._event.pressed:
                self.state |= bit
                self.hits |= bit
            else:
                self.state &= ~bit
        if self.keys.events.overflowed:
            self.keys.events.clear()
            self.keys.reset()
            self.state = 0

    def take_hits(self):
        """Return the bumpers pressed now or since the last call, and start again."""
        hits = self.hits | self.state
        self.hits = 0
        return hits


def names(bits):
    """'left+center' for the bits set, '-' for none."""
    found = [name for bit, name in zip(BITS, NAMES) if bits & bit]
    return "+".join(found) if found else "-"
