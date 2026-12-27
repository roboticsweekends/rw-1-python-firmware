# Guide 11: Driving a Square with Obstacles

Code for part 11 of the
[RW-1 Build and Programming Guide](https://www.patreon.com/cw/RoboticsWeekends/posts):
RW-1 turns more accurately, stops by itself at a hit, and goes around an
obstacle while it drives a square. No new hardware.
**The guide explains how it all works and how to set it up: start there.**

## New features

- Bump stop: the controller board stops the wheels at a hit, without waiting
  for the PC (`controller/lib/bump_stop.py`, setting `BUMP_STOP`).
- Moves that brake earlier and follow the fused heading (`pc/rw1_client.py`).
- `pc/drive_square.py`: drives a square and prints how far each turn missed.
- `pc/avoid_obstacles.py`: drives a square around the obstacles on it.

`pc/bump_test.py` is the bump test from guide 10, to measure again how far RW-1
drives after a hit.

| Folder | Goes to |
|---|---|
| `controller/` | the controller board's CIRCUITPY drive |
| `wifi/` | the Wi-Fi board's CIRCUITPY drive |
| `pc/` | your PC |
