# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Drive a square and go around the obstacles on it (guide 11), with the
bumpers, the encoders and the gyro.

    python avoid_obstacles.py --side 1 --right --host 192.168.4.1

At a hit the robot backs up, turns away from the bumper that was hit,
drives past the obstacle and goes on with the square.
"""
import argparse
import math
import time

import rw1_client
from rw1_client import DRIVE_PERIOD_S, Odometry, Recorder, Robot, RobotError

# The way around an obstacle, m
BACK_UP = 0.12         # back up this far: room to turn without touching the obstacle
SIDESTEP = 0.36        # then move this far to the side: 0.17 for the corners of the
                       # turning robot, 0.16 for a 0.2 m wide obstacle, 0.03 to spare
WIDER = 0.15           # and this much more after every new hit
PASS = 0.65            # drive this far past the obstacle before returning
CLOSE = 0.03           # m: near enough to the start at the end
MAX_HITS = 6           # hits on one side of the square before giving up

# Following a line
SPEED = 0.2            # m/s
K_HEADING = 3.0        # rad/s of correction per rad of heading error
K_OFFSET = 2.5         # rad of aim back to the line per m beside it
MAX_AIM = 35           # deg: the steepest way back to the line

LEFT, RIGHT = 1, -1    # side of the robot; turning left is positive
BUMPERS = (("bump_l", "left"), ("bump_c", "center"), ("bump_r", "right"))

# Pass on the side away from the hit. For any other hit, such as the center
# alone, --center decides
PASS_ON = {"left": RIGHT, "left+center": RIGHT, "right": LEFT, "center+right": LEFT}


def wrap(degrees):
    """The same angle between -180 and 180."""
    return (degrees + 180) % 360 - 180


class HitWatcher:
    """
    Remembers every bumper pressed since clear(): two bumpers hit together
    rarely close in the same sample. Telemetry comes in batches, and a short
    hit can sit in the middle of one, so it looks at every sample.
    """

    def __init__(self, robot):
        self._pressed = set()
        self._next = robot.on_samples      # the recorder, if there is one
        robot.on_samples = self._watch

    def _watch(self, samples):
        if self._next:
            self._next(samples)
        for sample in samples:
            for field, name in BUMPERS:
                if sample[field]:
                    self._pressed.add(name)

    @property
    def hit(self):
        """The bumpers pressed since clear(), such as "left+center", or ""."""
        return "+".join(name for _, name in BUMPERS if name in self._pressed)

    def clear(self):
        self._pressed = set()


class Line:
    """A straight line from the point (x, y), m, in the direction heading, deg."""

    def __init__(self, x, y, heading):
        self.x = x
        self.y = y
        self.heading = heading

    def position(self, pose):
        """Where a pose is: (m along the line, m to the left of it)."""
        angle = math.radians(self.heading)
        dx, dy = pose["x"] - self.x, pose["y"] - self.y
        return (dx * math.cos(angle) + dy * math.sin(angle),
                dy * math.cos(angle) - dx * math.sin(angle))

    def point(self, along):
        """The point (x, y) this far along the line."""
        angle = math.radians(self.heading)
        return self.x + along * math.cos(angle), self.y + along * math.sin(angle)


class Navigator:
    """
    Drives RW-1 along lines and around obstacles.

    :param int turn: LEFT or RIGHT, the direction of the square's corners.
    :param int center_side: The side to pass on after a hit in the center.
    :param float sidestep: How far to move to the side of an obstacle, m.
    """

    def __init__(self, robot, turn, center_side, sidestep=SIDESTEP):
        self.robot = robot
        self.turn = turn
        self.center_side = center_side
        self.sidestep = sidestep
        self.watcher = HitWatcher(robot)
        self.hits = 0
        self.odo = Odometry(robot)         # reads the robot's settings once

    def follow(self, line, length):
        """
        Follow a line up to `length` m from its start. Return "" at the end
        of the line, or the bumper that was hit.
        """
        robot = self.robot
        self.watcher.clear()
        to_go = max(0.0, length - line.position(robot.pose())[0])
        limit = robot.time_limit(to_go, SPEED, robot.limits["v_max"], self.odo.accel)
        while not self.watcher.hit:
            robot.check()
            robot.check_time(limit)
            pose = robot.pose()
            along, offset = line.position(pose)
            left = length - along - robot.sample["v"] * rw1_client.LAG
            if left <= 0:
                break
            # Aim back at the line: the farther beside it, the steeper
            aim = -math.degrees(K_OFFSET * offset)
            aim = max(-MAX_AIM, min(MAX_AIM, aim))
            error = math.radians(wrap(line.heading + aim - pose["fused"]))
            speed = max(rw1_client.V_MIN, min(SPEED, math.sqrt(2 * self.odo.accel * left)))
            robot.drive(speed, K_HEADING * error)
            time.sleep(DRIVE_PERIOD_S)
        # Come to rest, and only then look which bumpers were hit: a second one
        # can follow the first, and a hit can come while the robot slows down.
        # No robot.stop() here: it could end a STOP pressed on the web page
        robot.wait_still()
        robot.check()
        if self.watcher.hit:
            self.hits += 1
        return self.watcher.hit

    def turn_to(self, heading):
        """Turn on the spot to a heading. Errors of earlier turns don't add up."""
        self.robot.turn_angle(wrap(heading - self.robot.pose()["fused"]), odo=self.odo)

    def straight_on(self, heading, length):
        """Drive `length` m from here in the direction heading. Return the hit or ""."""
        pose = self.robot.pose()
        return self.follow(Line(pose["x"], pose["y"], heading), length)

    def go_to(self, x, y):
        """Drive straight to the point (x, y), if it is more than CLOSE away."""
        pose = self.robot.pose()
        dx, dy = x - pose["x"], y - pose["y"]
        distance = math.hypot(dx, dy)
        if distance > CLOSE:
            heading = math.degrees(math.atan2(dy, dx))
            self.turn_to(heading)
            if self.straight_on(heading, distance):
                print("  hit something on the way to the start")
                self.robot.drive_distance(-BACK_UP, odo=self.odo)   # room to turn

    def follow_side(self, line, length):
        """Follow one side of the square to its end, around every obstacle on it."""
        self.side_hits = 0
        while True:
            hit = self.follow(line, length)
            if not hit:
                return
            self.go_around(line, length, hit)

    def go_around(self, line, length, hit):
        """Pass the obstacle that was just hit. The robot ends beside the line."""
        side = PASS_ON.get(hit, self.center_side)
        start = line.position(self.robot.pose())[1]
        step = self.sidestep
        while True:
            self.side_hits += 1
            if self.side_hits > MAX_HITS:
                raise RobotError("no way around after {} hits".format(MAX_HITS))
            print("  hit: {}, passing on the {}".format(hit, "left" if side == LEFT else "right"))
            self.robot.drive_distance(-BACK_UP, odo=self.odo)

            # To the side, until the robot is `step` beside the place of the hit
            offset = line.position(self.robot.pose())[1]
            move = start + side * step - offset
            self.turn_to(line.heading + (90 if move > 0 else -90))
            hit = self.straight_on(line.heading + (90 if move > 0 else -90), abs(move))
            if hit:
                # Something is in the way on this side: try the other one
                side = -side
                continue

            # Past the obstacle. Inside the square, stop at the end of this
            # side: the next side leads away from the obstacle. Outside, the
            # next side leads back to it, so drive all the way past.
            self.turn_to(line.heading)
            distance = PASS
            if side == self.turn:
                distance = min(PASS, length - line.position(self.robot.pose())[0])
            hit = self.straight_on(line.heading, distance)
            if not hit:
                return
            step += WIDER


def drive_square(robot, side, turn, center_side, sidestep=SIDESTEP):
    """Drive the square. turn is LEFT or RIGHT. Return the number of hits."""
    navigator = Navigator(robot, turn, center_side, sidestep)
    line = Line(0.0, 0.0, 0.0)
    for i in range(4):
        print("side {}".format(i + 1))
        navigator.follow_side(line, side)
        # The next side starts at the corner of the square, not where the
        # robot is now, so what it missed here isn't carried on
        line = Line(*line.point(side), wrap(line.heading + turn * 90))
        if i == 3:
            navigator.go_to(0.0, 0.0)
        navigator.turn_to(line.heading)
    return navigator.hits


def main():
    parser = argparse.ArgumentParser(description="Drive a square around obstacles.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--side", type=float, default=1.0, help="side length, m")
    parser.add_argument("--right", action="store_true", help="turn right instead of left")
    parser.add_argument("--center", default="inside", choices=("inside", "outside"),
                        help="where to pass after a hit in the center")
    parser.add_argument("--sidestep", type=float, default=SIDESTEP,
                        help="m to the side of an obstacle: its width + 0.16")
    parser.add_argument("--out", default=time.strftime("obstacles-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()
    turn = RIGHT if args.right else LEFT
    center_side = turn if args.center == "inside" else -turn

    with Robot(args.host).connect() as robot:
        if "bump_l" not in robot.fields:
            raise SystemExit("This robot sends no bumper data: copy the code to both boards.")
        recorder = Recorder(robot)
        try:
            robot.wait_for_gyro()
            robot.reset_pose()
            time.sleep(0.3)
            print("Driving a {:.2f} m square. Ctrl+C stops.".format(args.side))
            hits = drive_square(robot, args.side, turn, center_side, args.sidestep)
            end = robot.pose()
            print("Done, {} hits. The robot thinks it is {:.1f} cm from its start, "
                  "heading {:+.1f} deg.".format(hits, 100 * math.hypot(end["x"], end["y"]),
                                                wrap(end["fused"])))
        except KeyboardInterrupt:
            print("\nStopped")
        except RobotError as error:
            print(error)
        # leaving the "with" block stops the robot
    recorder.save(args.out)
    print("Saved {} samples to {}".format(len(recorder.rows), args.out))


if __name__ == "__main__":
    main()
