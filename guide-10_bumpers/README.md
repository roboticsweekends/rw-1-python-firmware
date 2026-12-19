# Guide 10: Bumper Switches

Code for part 10 of the
[RW-1 Build and Programming Guide](https://www.patreon.com/cw/RoboticsWeekends/posts):
three bumper switches at the front of RW-1, read by the controller board,
and the experiments that test them.
**The guide explains how it all works and how to set it up: start there.**

## New features

- Three bumper switches, read by the controller board (`controller/lib/bumpers.py`).
- Bumpers and accelerometer in the telemetry and on the web page.
- Scripts to check the bumpers and measure a hit: `controller/check_bumpers.py`,
  `pc/bump_test.py`, `pc/watch_hits.py`.

| Folder | Goes to |
|---|---|
| `controller/` | the controller board's CIRCUITPY drive |
| `wifi/` | the Wi-Fi board's CIRCUITPY drive |
| `pc/` | your PC |
