# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Drive into an obstacle (guide 10): the robot drives straight at a set speed
until a bumper switch fires, then this script sends STOP at once. It reports
which bumper fired, the accelerometer's bump, how long the wheels kept turning
after the switch fired and how far they drove in that time (by the encoders),
and saves the run to a CSV file.

    python bump_test.py --speed 0.1
    python bump_test.py --speed 0.3 --out wall-0.3.csv

Put the robot 30-50 cm in front of an obstacle, square to it or at an angle.
Start slow. Against a wall the wheels slip after the hit; a light box that
slides away shows how far the robot really travels before it stops.
"""
import argparse
import math
import time

from rw1_client import DRIVE_PERIOD_S, Recorder, Robot, RobotError

K_HEADING = 3.0        # rad/s of correction per rad of heading error: keeps it straight
AFTER_S = 1.5          # keep recording this long after STOP
BUMP_G = 0.3           # g: a horizontal acceleration above this counts as a bump
BUMPERS = (("bump_l", "left"), ("bump_c", "center"), ("bump_r", "right"))


def pressed(sample):
    """Names of the bumpers pressed in a telemetry sample, e.g. 'left+center'."""
    return "+".join(name for field, name in BUMPERS if sample[field])


def horizontal_g(row):
    """Acceleration in the floor plane, g (the GY-521 lies flat: gravity is on z)."""
    return math.hypot(row["acc_x"], row["acc_y"])


def drive_until_bump(robot, speed, max_distance):
    """Drive straight until a bumper fires or max_distance is driven. Return the bumper names or ''."""
    # Telemetry comes in batches. A short press can sit in the middle of a batch,
    # so look at every sample, not only the newest one.
    hits = []
    record = robot.on_samples

    def watch(samples):
        if record:
            record(samples)
        for sample in samples:
            if not hits and pressed(sample):
                hits.append(pressed(sample))

    robot.on_samples = watch
    try:
        return drive_loop(robot, speed, max_distance, hits)
    finally:
        robot.on_samples = record


def drive_loop(robot, speed, max_distance, hits):
    while True:
        robot.check()
        s = robot.sample
        hit = hits[0] if hits else ""
        if hit:
            robot.stop()               # the reaction we measure: STOP as soon as the PC sees the hit
            return hit
        if s["x"] >= max_distance:
            robot.stop()
            return ""
        robot.drive(speed, -K_HEADING * math.radians(s["heading_enc"]))
        time.sleep(DRIVE_PERIOD_S)


def report(rows):
    """Print what the recording shows around the first bumper press."""
    fired = next((r for r in rows if pressed(r)), None)
    if fired is None:
        print("No bumper fired.")
        return
    last = rows[-1]
    moved = math.hypot(last["x"] - fired["x"], last["y"] - fired["y"])
    still = next((r for r in rows if r["t_s"] > fired["t_s"]
                  and abs(r["rpm_l"]) < 1 and abs(r["rpm_r"]) < 1), None)
    print("Switch fired at {:.2f} s: {} (speed then {:.2f} m/s)".format(
        fired["t_s"], pressed(fired), fired["v"]))
    if still:
        print("The wheels stopped {:.0f} ms after the switch fired.".format(
            (still["t_s"] - fired["t_s"]) * 1000))
    print("The wheels drove {:.1f} cm after the switch fired.".format(moved * 100))

    # The accelerometer within 0.3 s of the hit: the biggest bump, and when it first passed BUMP_G
    near = [r for r in rows if abs(r["t_s"] - fired["t_s"]) <= 0.3]
    peak = max(near, key=horizontal_g)
    print("Biggest acceleration within 0.3 s of the hit: {:.2f} g at {:+.0f} ms".format(
        horizontal_g(peak), (peak["t_s"] - fired["t_s"]) * 1000))
    first = next((r for r in near if horizontal_g(r) > BUMP_G), None)
    if first is None:
        print("The accelerometer didn't pass {} g near the hit.".format(BUMP_G))
    else:
        print("The accelerometer first passed {} g at {:+.0f} ms from the switch.".format(
            BUMP_G, (first["t_s"] - fired["t_s"]) * 1000))


def main():
    parser = argparse.ArgumentParser(description="Drive into an obstacle and measure the hit.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--speed", type=float, default=0.1, help="m/s")
    parser.add_argument("--max-distance", type=float, default=1.0,
                        help="m: stop here if no bumper fires")
    parser.add_argument("--out", default=time.strftime("bump-test-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error("--speed must be above 0: the bumpers are at the front")

    with Robot(args.host).connect() as robot:
        if "bump_l" not in robot.fields:
            raise SystemExit("This robot sends no bumper data: copy the guide 10 code to both boards.")
        recorder = Recorder(robot)
        start = 0                  # first row of the drive: report() looks only from here
        try:
            robot.wait_for_sample()
            robot.reset_pose()
            time.sleep(0.3)
            if pressed(robot.sample):
                raise SystemExit("A bumper is pressed already: move the robot back.")
            print("Driving at {} m/s...".format(args.speed))
            start = len(recorder.rows)
            hit = drive_until_bump(robot, args.speed, args.max_distance)
            print("Hit: {}".format(hit) if hit else "No hit within {} m".format(args.max_distance))
            robot.wait_still(AFTER_S)
        except KeyboardInterrupt:
            print("\nStopped")
        except RobotError as error:
            print(error)
        finally:
            robot.stop()
    recorder.save(args.out)
    fields = ["t_s"] + robot.fields
    report([dict(zip(fields, row)) for row in recorder.rows[start:]])
    print("Saved {} samples to {}".format(len(recorder.rows), args.out))


if __name__ == "__main__":
    main()
