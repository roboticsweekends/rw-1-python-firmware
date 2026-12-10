# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Measure the gyro bias: the turn rate the gyro reports while the robot
stands still. Leave the robot on the floor and don't touch it.

    python measure_gyro_bias.py --host 192.168.4.1
    python measure_gyro_bias.py --motors          # lift the robot first!

It records for 60 s and prints the average (the bias), the spread and how
much the bias moved from the first to the last 10 s. With --motors the
wheels turn slowly the whole time, to see what motor vibration does.
Every sample also goes to a CSV file, with the chip temperature.
"""
import argparse
import statistics
import time

from rw1_client import Recorder, Robot, RobotError

MOTOR_SPEED = 0.05     # m/s with --motors: slow, the robot is lifted
DATASHEET_BIAS = 20.0  # deg/s, the largest MPU-6050 zero-rate output (datasheet)
PART = 10.0            # s at the start and the end compared for the drift


def raw_rates(recorder, robot):
    """(time s, gyro rate with the bias still in, deg/s) for every sample."""
    t = robot.fields.index("gyro_rate") + 1    # +1: column 0 is t_s
    b = robot.fields.index("gyro_bias") + 1
    return [(row[0], row[t] + row[b]) for row in recorder.rows]


def record(robot, seconds, motors):
    recorder = Recorder(robot)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if motors:
            robot.drive(MOTOR_SPEED, 0)
        else:
            robot.keep_alive()
        time.sleep(0.05)
        robot.check()
    robot.drive(0, 0)
    return recorder


def report(samples, spread_limit):
    rates = [rate for _, rate in samples]
    bias = statistics.mean(rates)
    spread = statistics.pstdev(rates)
    t_end = samples[-1][0]
    first = statistics.mean(r for t, r in samples if t < PART)
    last = statistics.mean(r for t, r in samples if t > t_end - PART)
    print("Bias: {:+.3f} deg/s from {} samples".format(bias, len(rates)))
    print("Spread: {:.3f} deg/s (bias_spread setting: {})".format(spread, spread_limit))
    print("Drift: {:+.3f} deg/s from the first to the last {:.0f} s".format(last - first, PART))
    if abs(bias) > DATASHEET_BIAS:
        print("The bias is above the datasheet's {} deg/s: check that the robot "
              "stood still and that GYRO_SCALE is about 1".format(DATASHEET_BIAS))
    if spread > spread_limit:
        print("The spread is above bias_spread: the robot moved, or vibration reaches "
              "the sensor. The robot would refuse this as a standstill bias.")
    print('For wifi/settings.toml: GYRO_BIAS="{:.3f}"'.format(bias))


def main():
    parser = argparse.ArgumentParser(description="Measure the gyro bias at standstill.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--motors", action="store_true", help="turn the wheels slowly (lift the robot)")
    parser.add_argument("--out", default=time.strftime("gyro-bias-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()
    if args.seconds < 3 * PART:
        parser.error("--seconds must be {:.0f} or more".format(3 * PART))

    with Robot(args.host).connect() as robot:
        spread_limit = robot.params()["wifi_board"]["bias_spread"]["value"]
        robot.wait_for_sample()
        print("Recording {:.0f} s{}. Don't touch the robot.".format(
            args.seconds, " with the wheels turning" if args.motors else ""))
        try:
            recorder = record(robot, args.seconds, args.motors)
        except RobotError as error:
            print(error)
            return
    recorder.save(args.out)
    print("Saved {} samples to {}".format(len(recorder.rows), args.out))
    report(raw_rates(recorder, robot), spread_limit)


if __name__ == "__main__":
    main()
