# Recent: latest RW-1 firmware

This folder always holds the latest RW-1 firmware. It is currently the same
code as [`guide-9_imu/`](../guide-9_imu/) (Gyroscope-Accelerometer: Installing,
Configuring, Testing), part 9 of the
[RW-1 Build and Programming Guide](https://www.patreon.com/cw/RoboticsWeekends/posts),
and will be updated as new guides are published.

Builds on [`guide-8_pc-control/`](../guide-8_pc-control/), the same two
boards and PC scripts, plus a GY-521 gyro on the controller board's Maker port.

## What's new

- **Controller board:** `lib/imu.py` reads the gyro in every 20 ms pass and
  sends its angle in the telemetry. `check_imu.py` is the pre-flight check, and
  `check_level.py` uses the accelerometer to check that the module lies flat.
  New settings: `GYRO_RANGE`, `GYRO_FILTER`.
- **Both boards:** `lib/link.py` has a longer telemetry frame (gyro angle,
  status, temperature). **Update both boards together:** old and new boards
  can't read each other's telemetry.
- **Wi-Fi board:** `lib/heading_filter.py` (encoder, gyro and fused heading,
  gyro bias, slip flag) and `lib/pose.py` (x, y and heading). The web page
  shows them, and the CSV download includes them. New `GYRO_*`, `HEADING_*`,
  `SLIP_*` and `BIAS_*` settings.
- **`pc/`:** `rw1_client.py` can turn and drive by the gyro or fused heading
  (`turn_angle(90, heading="fused")`). New scripts: `measure_gyro_bias.py`,
  `measure_gyro_scale.py` (the robot spins ten times, you line it up with the
  mark in the air), `pose_test.py`, `square_test.py` and `line_test.py`
  (follow a line and steer back to it after a push).
- **`sim/`:** PC simulation of the pose code (not copied to the boards):
  `python3 sim/sim_pose.py`.

| Folder | Goes to |
|---|---|
| `controller/` | the controller board's CIRCUITPY drive |
| `wifi/` | the Wi-Fi board's CIRCUITPY drive |
| `pc/` | your PC |
