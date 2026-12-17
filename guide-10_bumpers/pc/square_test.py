# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Square test of guide 9: drive squares with the turns measured by the
encoders, the gyro or the fused heading, and compare how well they close.

    python square_test.py --heading fused --runs 5 --side 1.0 --host 192.168.4.1
    python square_test.py --heading encoder --runs 5 --right

Mark the start on the floor (position and direction). After each run the
script prints where the robot thinks it ended; measure where it really
ended from the start mark with a tape measure. Each run goes to a CSV file.
"""
import argparse
import time

from rw1_client import Recorder, Robot, RobotError


def drive_square(robot, side, angle, heading):
    """Drive one square. Return the four turn angles the chosen heading measured."""
    turns = []
    for _ in range(4):
        robot.drive_distance(side, heading=heading)
        turns.append(robot.turn_angle(angle, heading=heading))
    return turns


def one_run(robot, args, number):
    print("Keep the robot still on the start mark: measuring the gyro bias...")
    robot.wait_for_gyro()
    robot.reset_pose()
    recorder = Recorder(robot)
    turns = drive_square(robot, args.side, -90 if args.right else 90, args.heading)
    time.sleep(0.3)               # let the last telemetry arrive
    p = robot.pose()
    out = "{}-{}.csv".format(args.out, number)
    recorder.save(out)
    print("Run {}: turns {} deg".format(number, " ".join("{:+.1f}".format(t) for t in turns)))
    print("  robot thinks: x {:+.3f} m, y {:+.3f} m, heading enc {:+.1f} gyro {:+.1f} "
          "fused {:+.1f} deg (saved to {})".format(
              p["x"], p["y"], p["encoder"], p["gyro"], p["fused"], out))


def main():
    parser = argparse.ArgumentParser(description="Square test: compare encoder, gyro and fused turns.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--heading", default="fused", choices=("encoder", "gyro", "fused"),
                        help="heading used to drive straight and to end the turns")
    parser.add_argument("--side", type=float, default=1.0, help="side length, m")
    parser.add_argument("--right", action="store_true", help="turn right (clockwise)")
    parser.add_argument("--runs", type=int, default=1)
    parser.add_argument("--out", default=time.strftime("square-%Y%m%d-%H%M%S"))
    args = parser.parse_args()

    with Robot(args.host).connect() as robot:
        try:
            for number in range(1, args.runs + 1):
                one_run(robot, args, number)
                if number < args.runs:
                    robot.wait_for_enter("Measure the end point, put the robot back on "
                                         "the start mark and press Enter. ")
        except KeyboardInterrupt:
            print("\nStopped")
        except RobotError as error:
            print(error)


if __name__ == "__main__":
    main()
