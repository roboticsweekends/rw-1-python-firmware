# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
First test of guide 9: drive a test profile and compare, after each step,
where the robot should be with where it thinks it is (x, y and the encoder,
gyro and fused headings).

    python pose_test.py --length 1.0 --heading fused --host 192.168.4.1

Needs a clear floor of about length + 0.5 m in both directions. Steps:
stand still, straight, spin left and right, a square each way, reverse,
a push (you push its front sideways while it drives) and a turn by hand
(lifted, in the air).
The whole run is saved to a CSV file.
"""
import argparse
import time

from rw1_client import Recorder, Robot, RobotError


def show(robot, recorder, step, expected, rows_before):
    """Print the expected pose next to the robot's, and the slip samples of this step."""
    time.sleep(0.3)               # let the last telemetry arrive
    p = robot.pose()
    slip_col = robot.fields.index("slip") + 1      # +1: column 0 is t_s
    slips = sum(row[slip_col] for row in recorder.rows[rows_before:])
    x, y, heading = (value_text(v) for v in expected)
    print("{:18s} expected x {} y {} heading {} | robot x {:+.3f} y {:+.3f} "
          "heading enc {:+6.1f} gyro {:+6.1f} fused {:+6.1f} | slip samples {}".format(
              step, x, y, heading, p["x"], p["y"], p["encoder"], p["gyro"], p["fused"], slips))


def value_text(value):
    """An expected value as text; None means "not known" (after a slip or a turn by hand)."""
    return "   ?  " if value is None else "{:+6.2f}".format(value)


def square(robot, side, angle, heading):
    for _ in range(4):
        robot.drive_distance(side, heading=heading)
        robot.turn_angle(angle, heading=heading)


def run_steps(robot, recorder, length, heading):
    """Each step: (name, what to do, the expected pose after it: x, y, heading)."""
    steps = [
        ("straight", lambda: robot.drive_distance(length, heading=heading), (length, 0, 0)),
        ("spin left 360", lambda: robot.turn_angle(360, heading=heading), (length, 0, 360)),
        ("spin right 360", lambda: robot.turn_angle(-360, heading=heading), (length, 0, 0)),
        ("square left", lambda: square(robot, length / 2, 90, heading), (length, 0, 360)),
        ("square right", lambda: square(robot, length / 2, -90, heading), (length, 0, 0)),
        ("reverse", lambda: robot.drive_distance(-length, heading=heading), (0, 0, 0)),
    ]
    for name, action, expected in steps:
        before = len(recorder.rows)
        action()
        show(robot, recorder, name, expected, before)

    before = len(recorder.rows)
    robot.wait_for_enter("Push: press Enter. While the robot drives forward, push its "
                         "front sideways, a few centimetres. ")
    robot.drive_distance(length / 2, heading=heading)
    show(robot, recorder, "push", (None, None, None), before)

    before = len(recorder.rows)
    start = robot.pose()["fused"]      # the push turned the robot by an unknown angle
    robot.wait_for_enter("Turn by hand: lift the robot, turn it 90 deg to the left in "
                         "the air, put it down, then press Enter. ")
    show(robot, recorder, "turned by hand", (None, None, start + 90), before)


def main():
    parser = argparse.ArgumentParser(description="Guide 9 first test: pose after each step.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--length", type=float, default=1.0, help="straight length, m")
    parser.add_argument("--heading", default="fused", choices=("encoder", "gyro", "fused"),
                        help="heading used to drive straight and to end the turns")
    parser.add_argument("--out", default=time.strftime("pose-test-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()

    with Robot(args.host).connect() as robot:
        recorder = Recorder(robot)
        try:
            print("Keep the robot still: measuring the gyro bias...")
            robot.wait_for_gyro()
            robot.reset_pose()
            run_steps(robot, recorder, args.length, args.heading)
        except KeyboardInterrupt:
            print("\nStopped")
        except RobotError as error:
            print(error)
    recorder.save(args.out)
    print("Saved {} samples to {}".format(len(recorder.rows), args.out))


if __name__ == "__main__":
    main()
