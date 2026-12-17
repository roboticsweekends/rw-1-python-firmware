# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Check the three bumper switches (guide 10). Run it from Thonny.

Press each bumper by hand: the script prints every press and release with
the time since the start, and which bumpers are pressed at that moment.
Touch each bumper in the middle, at its ends and across the seams between
them, and note which switches fire. Stop with Ctrl+C.

Each pin's GPIO LED on the board shows the wiring too: once the pull-ups
are on (this script or the guide 10 code.py), it is on while its bumper is
free and goes off while it is pressed.
"""
import time

import keypad

import bumpers


def main():
    bumper = bumpers.Bumpers()
    event = keypad.Event()
    pressed = 0
    start = time.monotonic()
    print("Press the bumpers one at a time (Ctrl+C to stop).")
    while True:
        while bumper.keys.events.get_into(event):
            bit = bumpers.BITS[event.key_number]
            if event.pressed:
                pressed |= bit
            else:
                pressed &= ~bit
            print("{:8.3f} s  {:<6} {:<8}  pressed now: {}".format(
                time.monotonic() - start,
                bumpers.NAMES[event.key_number],
                "pressed" if event.pressed else "released",
                bumpers.names(pressed)))
        if bumper.keys.events.overflowed:
            bumper.keys.events.clear()
            print("Too many events at once: some were lost")
        time.sleep(0.005)


main()
