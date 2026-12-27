# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Drive a square and print how far each turn missed 90 degrees.

    python drive_square.py --side 1 --right --host 192.168.4.1

To see how the turns ended before guide 11: --lag 0.1 --brake 0.7 --heading encoder
"""
import argparse
import math
import time

import rw1_client
from rw1_client import Odometry, Recorder, Robot, RobotError


def main():
    parser = argparse.ArgumentParser(description="Drive a square and measure the turns.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--side", type=float, default=1.0, help="side length, m")
    parser.add_argument("--right", action="store_true", help="turn right instead of left")
    parser.add_argument("--heading", default="fused", choices=sorted(rw1_client.HEADINGS))
    parser.add_argument("--lag", type=float, default=rw1_client.LAG,
                        help="s: brake this much ahead")
    parser.add_argument("--brake", type=float, default=rw1_client.BRAKE,
                        help="share of the acceleration limits to brake with")
    parser.add_argument("--out", default=time.strftime("square-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()
    rw1_client.LAG = args.lag
    rw1_client.BRAKE = args.brake

    with Robot(args.host).connect() as robot:
        recorder = Recorder(robot)
        angle = -90 if args.right else 90
        try:
            if args.heading != "encoder":
                robot.wait_for_gyro()
            robot.reset_pose()
            time.sleep(0.3)
            odo = Odometry(robot, args.heading)
            print("Driving a {:.2f} m square, turning {}. Ctrl+C stops.".format(
                args.side, "right" if args.right else "left"))
            for i in range(4):
                dist, drift = robot.drive_distance(args.side, odo=odo)
                turned = robot.turn_angle(angle, odo=odo)
                print("side {}: {:.3f} m (heading drift {:+.1f} deg), turn {:+.1f} deg, "
                      "{:+.1f} too far".format(i + 1, dist, math.degrees(drift), turned,
                                               abs(turned) - 90))
            end = robot.pose()
            print("The robot thinks it ended {:.1f} cm from its start.".format(
                100 * math.hypot(end["x"], end["y"])))
        except KeyboardInterrupt:
            print("\nStopped")
        except RobotError as error:
            print(error)
        # leaving the "with" block stops the robot
    recorder.save(args.out)
    print("Saved {} samples to {}".format(len(recorder.rows), args.out))


if __name__ == "__main__":
    main()
