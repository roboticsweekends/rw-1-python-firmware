# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Watch the bumper switches and the accelerometer side by side (guide 10).
The robot stands still; push the bumpers slowly by hand, tap them, knock on
the robot's side. Every bumper press and release and every bump the
accelerometer feels is printed as it happens, and the run is saved to a CSV
file when you stop with Ctrl+C.

    python watch_hits.py
    python watch_hits.py --threshold 0.2
"""
import argparse
import math
import time

from rw1_client import Recorder, Robot, RobotError

BUMPERS = (("bump_l", "left"), ("bump_c", "center"), ("bump_r", "right"))
QUIET_S = 0.3          # a new accelerometer bump only after this long below the threshold


class Watcher:
    """Prints the bumper changes and the accelerometer bumps in each telemetry batch."""

    def __init__(self, threshold):
        self.threshold = threshold
        self.t = 0.0
        self.last_ms = None
        self.pressed = ""
        self.bump_peak = 0.0       # g, biggest value of the bump going on, 0 if none
        self.quiet_since = 0.0

    def samples(self, batch):
        for s in batch:
            if self.last_ms is not None:
                self.t += ((s["ms"] - self.last_ms) % 65536) / 1000
            self.last_ms = s["ms"]
            self.check_bumpers(s)
            self.check_accel(s)

    def check_bumpers(self, s):
        now = "+".join(name for field, name in BUMPERS if s[field])
        if now != self.pressed:
            print("{:8.2f} s  bumpers: {}".format(self.t, now or "free"))
            self.pressed = now

    def check_accel(self, s):
        g = math.hypot(s["acc_x"], s["acc_y"])     # in the floor plane: gravity is on z
        if g > self.threshold:
            if self.bump_peak == 0.0:
                print("{:8.2f} s  accelerometer: bump".format(self.t))
            self.bump_peak = max(self.bump_peak, g)
            self.quiet_since = self.t
        elif self.bump_peak and self.t - self.quiet_since > QUIET_S:
            print("{:8.2f} s  accelerometer: bump over, peak {:.2f} g".format(self.t, self.bump_peak))
            self.bump_peak = 0.0


def main():
    parser = argparse.ArgumentParser(description="Watch the bumpers and the accelerometer.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--threshold", type=float, default=0.3,
                        help="g in the floor plane that counts as a bump")
    parser.add_argument("--out", default=time.strftime("hits-%Y%m%d-%H%M%S.csv"))
    args = parser.parse_args()

    robot = Robot(args.host).connect()
    if "bump_l" not in robot.fields:
        robot.close()
        raise SystemExit("This robot sends no bumper data: copy the guide 10 code to both boards.")
    recorder = Recorder(robot)
    record = robot.on_samples      # the recorder's function: call it, then the watcher
    watcher = Watcher(args.threshold)

    def both(batch):
        record(batch)
        watcher.samples(batch)
    robot.on_samples = both

    print("Push, tap and knock (Ctrl+C to stop).")
    try:
        while True:
            robot.keep_alive()
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    except (RobotError, OSError) as error:
        print("\n{}".format(error))
    robot.close()
    recorder.save(args.out)
    print("\nSaved {} samples to {}".format(len(recorder.rows), args.out))


if __name__ == "__main__":
    main()
