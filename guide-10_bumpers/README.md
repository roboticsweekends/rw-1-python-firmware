# Guide 10: Bumper Switches

Code for part 10 of the
[RW-1 Build and Programming Guide](https://www.patreon.com/cw/RoboticsWeekends/posts):
three bumper switches at the front of RW-1, read by the controller board,
and the experiments that test them.
**The guide explains how it all works and how to set it up: start there.**

Builds on [`guide-9_imu/`](../guide-9_imu/), the same two boards.

## New features

- Three bumper switches on GP26 (left), GP27 (center) and GP28 (right),
  each between its pin and ground, read with the internal pull-ups and
  debounced by CircuitPython's `keypad` module (`controller/lib/bumpers.py`).
- The telemetry carries the bumpers pressed and the accelerometer reading
  (`bump_l`, `bump_c`, `bump_r`, `acc_x`, `acc_y`, `acc_z`); the web page
  shows the bumpers under the gyro status.
- `controller/check_bumpers.py`: press the bumpers by hand and see which
  switches fire (run it from Thonny).
- `pc/bump_test.py`: drive into an obstacle and measure the hit: which
  bumper fired, the accelerometer's bump, and how long and how far the
  wheels kept going after the switch fired.
- `pc/watch_hits.py`: the bumpers and the accelerometer side by side while
  you push, tap and knock on the standing robot.

Both boards need the new code: the telemetry frame is longer than in guide 9.

| Folder | Goes to |
|---|---|
| `controller/` | the controller board's CIRCUITPY drive |
| `wifi/` | the Wi-Fi board's CIRCUITPY drive |
| `pc/` | your PC |
