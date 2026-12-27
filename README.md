# rw-1-python-firmware

CircuitPython firmware and Python scripts for **RW-1**, a differential-drive
robot by Robotics Weekends.

This repository is the companion code for the Robotics Weekends
**["RW-1 Build and Programming Guide"](https://www.patreon.com/cw/RoboticsWeekends/posts)**. Each guide in the series builds on the
previous one, and the code here is kept exactly as it stands at the end of
each guide, so you can follow along step by step or jump straight to the
latest firmware.

## Hardware

- Cytron Motion 2350 Pro (RP2350) controller running CircuitPython
- Two DC gear motors on the board's M1 (left) and M2 (right) channels
- Two quadrature wheel encoders
- From guide 7: an ESP32-S3-Zero Wi-Fi board running CircuitPython, wired to
  the controller over a serial link
- From guide 10: three roller-lever bumper switches at the front

## Repository layout

| Folder | Guide | What it contains |Post|
|---|---|---|---|
| [`guide-3_motor-test/`](guide-3_motor-test/) | 3 | Motor wiring check: drives both wheels open loop, no encoders | [Link](https://www.patreon.com/RoboticsWeekends/posts/3-rw-1-robot-172695270) |
| [`guide-5_closed-loop/`](guide-5_closed-loop/) | 5 | Encoder check, calibration scripts and closed-loop (feedforward + PI) wheel speed control | [Link](https://www.patreon.com/RoboticsWeekends/posts) |
| [`guide-6_kinematics/`](guide-6_kinematics/) | 6 | Differential drive kinematics: drive by linear and angular speed, wheel and track calibration scripts, rectangle test | [Link](https://www.patreon.com/RoboticsWeekends/posts/6-rw-1-robot-175028720) |
| [`guide-7_wifi-control/`](guide-7_wifi-control/) | 7 | Wireless control: ESP32-S3 Wi-Fi board, serial link, web page (drive, telemetry, settings, Wi-Fi set-up), JSON/WebSocket API | [Link](https://www.patreon.com/cw/RoboticsWeekends/posts) |
| [`guide-8_pc-control/`](guide-8_pc-control/) | 8 | PC control and code updates over Wi-Fi: Python scripts for the PC, Update tab | [Link](https://www.patreon.com/cw/RoboticsWeekends/posts) |
| [`guide-9_imu/`](guide-9_imu/) | 9 | Gyroscope-accelerometer (GY-521): gyro, encoder and fused headings, slip flag, x and y, bias and scale calibration, level and line tests | [Link](https://www.patreon.com/cw/RoboticsWeekends/posts) |
| [`guide-10_bumpers/`](guide-10_bumpers/) | 10 | Bumper switches: three switches read with `keypad`, bumpers and accelerometer in the telemetry, bumper check, bump test and hit watcher | [Link](https://www.patreon.com/cw/RoboticsWeekends/posts) |
| [`guide-11_obstacles/`](guide-11_obstacles/) | 11 | Obstacles: bump stop on the controller board, more accurate turns, a square driven around obstacles | [Link](https://www.patreon.com/cw/RoboticsWeekends/posts) |
| [`recent/`](recent/) | latest | The final state of the firmware, currently the same as `guide-11_obstacles/` | |

- `guide-N_<topic>/` folders hold the code developed in guide N. They are
  snapshots: they don't change when later guides add new features.
- `recent/` always holds the latest firmware. Use it if you just want the
  most up-to-date code for your robot.

Guides without a folder cover mechanics and electronics only.

## Installing on the robot

1. Install CircuitPython on the Cytron Motion 2350 Pro and connect it over USB.
   It shows up as a drive named **CIRCUITPY**.
2. Pick a folder (`recent/` or the `guide-N_*` folder you are working on) and
   copy **its contents** to the root of the CIRCUITPY drive, replacing what is
   there. From guide 7 on there are two boards: copy `controller/` to the
   controller board and `wifi/` to the Wi-Fi board (see the folder's README).
   From guide 8 on, code changes can also go over Wi-Fi from the robot's web
   page.
3. The board restarts and runs `code.py`. Open the serial console (for example
   in Thonny) to see its output.

Put the robot on blocks with the wheels off the ground before the first run.

Robot parameters (wheel size, encoder counts, controller gains, ...) are in
`settings.toml` on the CIRCUITPY drive; see the folder's README for details.

## License

See [LICENSE](LICENSE).
