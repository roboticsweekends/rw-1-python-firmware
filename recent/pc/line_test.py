# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Back on the line (guide 9): follow a straight line and steer back after a push.

    python line_test.py --heading encoder
    python line_test.py --heading fused
"""
import argparse
import math
import time

from rw1_client import DRIVE_PERIOD_S, Recorder, Robot, RobotError

SOURCES = {"encoder": 0, "fused": 2}   # values of the heading_source setting
SPEED = 0.15        # m/s
K_HEADING = 2.5     # rad/s of turn per rad of heading error
K_OFFSET = 10.0     # rad/s of turn per m off the line
W_MAX = 1.5         # rad/s, the fastest correcting turn


def follow_line(robot, length, heading):
    """Drive `length` m along the line, steering back after any push. Return the largest |y| seen, m."""
    y_max = 0.0
    while True:
        robot.check()
        p = robot.pose()
        if p["x"] >= length:
            break
        y_max = max(y_max, abs(p["y"]))
        w = -K_HEADING * math.radians(p[heading]) - K_OFFSET * p["y"]
        robot.drive(SPEED, max(-W_MAX, min(W_MAX, w)))
        time.sleep(DRIVE_PERIOD_S)
    robot.wait_still()
    return y_max


def main():
    parser = argparse.ArgumentParser(description="Follow a line and steer back to it after a push.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--heading", default="fused", choices=sorted(SOURCES),
                        help="the heading the robot's position follows during the run")
    parser.add_argument("--length", type=float, default=2.5, help="line length, m")
    parser.add_argument("--out", default=time.strftime("line-test-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()

    with Robot(args.host).connect() as robot:
        old = robot.params()["wifi_board"]["heading_source"]["value"]
        robot.set_params(wifi_board={"heading_source": SOURCES[args.heading]})
        recorder = Recorder(robot)
        try:
            print("Keep the robot still: measuring the gyro bias...")
            robot.wait_for_gyro()
            robot.reset_pose()
            time.sleep(0.3)
            print("Following the line by the {} heading. Push the front sideways "
                  "at about 1 m.".format(args.heading))
            y_max = follow_line(robot, args.length, args.heading)
            p = robot.pose()
            print("The robot thinks it is {:.1f} cm from the line (at most {:.1f} cm during "
                  "the run).".format(abs(p["y"]) * 100, y_max * 100))
            print("Headings: encoder {:+.1f}, gyro {:+.1f}, fused {:+.1f} deg. Now measure "
                  "where it really is.".format(p["encoder"], p["gyro"], p["fused"]))
        except KeyboardInterrupt:
            print("\nStopped")
        except RobotError as error:
            print(error)
        finally:
            robot.stop()
            robot.set_params(wifi_board={"heading_source": old})
    recorder.save(args.out)
    print("Saved {} samples to {}".format(len(recorder.rows), args.out))


if __name__ == "__main__":
    main()
