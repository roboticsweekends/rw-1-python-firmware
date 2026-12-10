# Guide 9: Gyroscope-Accelerometer

Code for part 9 of the
[RW-1 Build and Programming Guide](https://www.patreon.com/cw/RoboticsWeekends/posts):
installing, configuring and testing a GY-521 (MPU-6050) on RW-1.
**The guide explains how it all works and how to set it up: start there.**

## What it adds

- The GY-521 on the controller board's Maker port, read in the wheel loop.
- Three headings on the Wi-Fi board: from the encoders, from the gyro, and
  both fused, with gyro bias correction and slip detection.
- PC scripts to calibrate the gyro and test the robot's pose.

| Folder | Goes to |
|---|---|
| `controller/` | the controller board's CIRCUITPY drive |
| `wifi/` | the Wi-Fi board's CIRCUITPY drive |
| `pc/` | your PC |
