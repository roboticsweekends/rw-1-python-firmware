# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
PC simulation of wifi/lib/pose.py and wifi/lib/heading_filter.py (guide 9).

Not copied to the boards. Run it on a PC with Python 3.8+:

    python3 sim/sim_pose.py

A simulated RW-1 drives a test profile and sends telemetry frames like the
controller board does: 20 ms apart, cumulative encoder counts, a wrapping
16-bit ms time and a wrapping int32 gyro angle in 0.0001 deg. The gyro has a
known bias that drifts, a scale error and noise; the encoders see a track
width 1% off. The profile has a slip event, a robot turned by hand, a lost
frame and failed gyro reads. Every check prints PASS or FAIL.

All numbers here are simulated, not measured on the robot.
"""
import ast
import math
import os
import random
import sys

WIFI_LIB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "wifi", "lib")
sys.path.insert(0, WIFI_LIB)

import link                                  # noqa: E402
from controller import Controller            # noqa: E402
from heading_filter import corrected_scale   # noqa: E402
from pose import Pose                        # noqa: E402

PERIOD = 0.02            # s, controller board telemetry period
TICKS_PER_REV = 1975
WHEEL_DIAMETER = 0.080   # m, the same in the settings and in the simulated robot
TRACK_SETTING = 0.195    # m, the track_width setting
TRACK_TRUE = 0.197       # m, the simulated robot's real track (1% off)

GYRO_BIAS = -1.30        # deg/s at start-up (injected)
GYRO_DRIFT = 0.002       # deg/s per s, the bias wandering as the chip warms up
GYRO_SCALE_TRUE = 1.03   # the sensor reports 3% too much turn
GYRO_NOISE = 0.1         # deg/s, standard deviation per frame

LOST_FRAME = 1500        # this frame never arrives
FAILED_READS = range(2000, 2003)   # frames with the "gyro read failed" status bit


def config_defaults():
    """The defaults in the _FIELDS table of wifi/lib/config.py, as {name: value}."""
    with open(os.path.join(WIFI_LIB, "config.py")) as f:
        tree = ast.parse(f.read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and node.targets[0].id == "_FIELDS":
            return {field.elts[1].value: ast.literal_eval(field.elts[2])
                    for field in node.value.elts}
    raise RuntimeError("_FIELDS not found in config.py")


class Settings:
    """Wi-Fi board settings with the defaults of wifi/lib/config.py."""

    def __init__(self):
        self.__dict__.update(config_defaults())
        self.wheel_diameter = WHEEL_DIAMETER
        self.track_width = TRACK_SETTING


class FakeController:
    """The fields of controller.Controller that pose.Pose reads."""

    def __init__(self):
        self.ms = 0
        self.pos_left = self.pos_right = 0
        self.gyro_angle = 0
        self.gyro_status = 0
        self.rpm_left = self.rpm_right = 0.0
        self.target_left = self.target_right = 0.0

    def param(self, name, default=None):
        return TICKS_PER_REV if name == "ticks_per_rev" else default


# Test profile: (name, seconds, v in m/s, w in deg/s, mode)
#   still: targets zero, nothing moves
#   drive: the wheels drive the robot
#   hand:  someone turns the robot, the wheels don't turn (encoders see nothing)
#   slip:  the left wheel spins on a slick patch, the robot doesn't move
def nudge(t):
    return 30 * math.sin(2 * math.pi * t)


SQUARE = []
for _ in range(4):
    SQUARE += [("straight", 5.0, 0.2, 0.0, "drive"), ("turn", 1.0, 0.0, 90.0, "drive")]

PROFILE = [
    ("nudged at start", 1.0, 0.0, nudge, "hand"),
    ("still", 3.0, 0.0, 0.0, "still"),
    ("straight 2 m", 10.0, 0.2, 0.0, "drive"),
    ("spin CCW", 4.0, 0.0, 90.0, "drive"),
    ("spin CW", 4.0, 0.0, -90.0, "drive"),
    ("still", 2.0, 0.0, 0.0, "still"),
] + SQUARE + [
    ("still", 2.0, 0.0, 0.0, "still"),
    ("slip", 0.5, 0.2, 0.0, "slip"),
    ("still", 2.0, 0.0, 0.0, "still"),
    ("kidnap 90 deg", 2.0, 0.0, 45.0, "hand"),
    ("still", 3.0, 0.0, 0.0, "still"),
    ("reverse 1 m", 5.0, -0.2, 0.0, "drive"),
    ("still", 2.0, 0.0, 0.0, "still"),
]


class SimRobot:
    """The true robot, its encoders and its gyro."""

    def __init__(self, seed):
        self.rand = random.Random(seed)
        self.t = 0.0
        self.x = self.y = self.heading = 0.0        # true pose, m and deg
        self.wheel_left = self.wheel_right = 0.0    # m each wheel rolled
        self.gyro = 2 ** 31 / 1e4 - 5.0             # deg; the int32 wraps 5 deg in
        self.ms0 = 65000                            # the 16-bit ms wraps after 0.5 s

    def bias(self):
        return GYRO_BIAS + GYRO_DRIFT * self.t

    def step(self, v, w, mode, ctrl):
        """Move for one period and fill in a telemetry frame."""
        dt = PERIOD
        if mode in ("still", "slip"):
            body_v = body_w = 0.0
        elif mode == "hand":
            body_v, body_w = 0.0, w
        else:
            body_v, body_w = v, w
        # Wheels: driven wheels follow the body; a slipping wheel spins alone
        half = math.radians(body_w) * TRACK_TRUE / 2 if mode == "drive" else 0.0
        v_left = (body_v - half) if mode == "drive" else 0.0
        v_right = (body_v + half) if mode == "drive" else 0.0
        if mode == "slip":
            v_left = v
        self.wheel_left += v_left * dt
        self.wheel_right += v_right * dt
        # True pose
        mid = math.radians(self.heading + body_w * dt / 2)
        self.x += body_v * dt * math.cos(mid)
        self.y += body_v * dt * math.sin(mid)
        self.heading += body_w * dt
        # Gyro: scale error, bias, noise
        rate = GYRO_SCALE_TRUE * body_w + self.bias() + self.rand.gauss(0, GYRO_NOISE)
        self.gyro += rate * dt
        self.t += dt
        self._fill(ctrl, v_left, v_right, mode)

    def _fill(self, ctrl, v_left, v_right, mode):
        per_tick = math.pi * WHEEL_DIAMETER / TICKS_PER_REV
        to_rpm = 60 / (math.pi * WHEEL_DIAMETER)
        ctrl.ms = int(self.ms0 + self.t * 1000 + 0.5) % 65536
        ctrl.pos_left = int(math.floor(self.wheel_left / per_tick))
        ctrl.pos_right = int(math.floor(self.wheel_right / per_tick))
        counts = int(round(self.gyro * 1e4))
        ctrl.gyro_angle = (counts + 2 ** 31) % 2 ** 32 - 2 ** 31   # int32 wrap
        ctrl.rpm_left, ctrl.rpm_right = v_left * to_rpm, v_right * to_rpm
        driving = mode in ("drive", "slip")
        ctrl.target_left = ctrl.rpm_left if driving else 0.0
        ctrl.target_right = ctrl.rpm_right if driving else 0.0


def run(profile, settings, drop=None, failed=(), seed=1):
    """
    Drive the profile. Return the robot, the pose and a log: one row per frame
    with (time, segment name, slip flag, bias error, ready).
    """
    robot = SimRobot(seed)
    ctrl = FakeController()
    pose = Pose(settings, ctrl)
    robot.step(0, 0, "still", ctrl)
    pose.update()                       # first frame: the starting point
    log = []
    frame = 0
    for name, seconds, v, w, mode in profile:
        for _ in range(int(round(seconds / PERIOD))):
            w_now = w(robot.t) if callable(w) else w
            robot.step(v, w_now, mode, ctrl)
            frame += 1
            ctrl.gyro_status = 1 if frame in failed else 0
            if frame == drop:
                continue
            pose.update()
            f = pose.filter
            log.append((robot.t, name, f.slip, f.bias - robot.bias(), f.ready))
    return robot, pose, log


def check(name, ok, detail):
    print("{} {}: {}".format("PASS" if ok else "FAIL", name, detail))
    return ok


def check_startup_bias():
    """The nudge at start-up is rejected; the still window then finds the bias."""
    profile = PROFILE[:2]
    robot, pose, log = run(profile, Settings())
    ready_at = next((row[0] for row in log if row[4]), None)
    error = pose.filter.bias - robot.bias()
    ok = ready_at is not None and ready_at > 1.0 and abs(error) < 0.02
    return check("start-up bias", ok,
                 "injected {:.3f} deg/s, found {:.3f} deg/s at t = {:.2f} s".format(
                     robot.bias(), pose.filter.bias, ready_at or -1))


def check_scale():
    """Ten turns by hand: corrected_scale() recovers the injected scale error."""
    settings = Settings()
    profile = [("still", 3.0, 0.0, 0.0, "still"),
               ("ten turns by hand", 40.0, 0.0, 90.0, "hand"),
               ("still", 2.0, 0.0, 0.0, "still")]
    robot, pose, _ = run(profile, settings)
    # The gyro heading counts from the end of the start-up window; take the
    # turn the gyro reported over the whole run and the true turn
    measured = pose.filter.heading_gyro
    scale = corrected_scale(settings.gyro_scale, measured, robot.heading)
    error = scale * GYRO_SCALE_TRUE - 1
    return check("gyro scale", abs(error) < 0.002,
                 "gyro said {:.1f} deg for {:.1f} deg, gyro_scale = {:.4f} "
                 "(exact {:.4f}, error {:+.2%})".format(
                     measured, robot.heading, scale, 1 / GYRO_SCALE_TRUE, error))


def check_slip(log):
    """The slip flag fires in the slip and kidnap segments and nowhere else."""
    fired = {name for _, name, slip, _, _ in log if slip}
    expected = {"slip", "kidnap 90 deg"}
    # The flag may stay up for SLIP_HOLD into the next "still" segment
    false = [t for t, name, slip, _, _ in log if slip and name not in expected | {"still"}]
    ok = expected <= fired and not false
    return check("slip flag", ok, "fired in {}, false alarms: {}".format(
        sorted(fired), len(false)))


def check_kidnap_bias(log):
    """Turning the robot by hand at standstill doesn't spoil the bias."""
    worst = max(abs(err) for t, name, _, err, ready in log if ready and t > 5.0)
    return check("bias during the run", worst < 0.1,
                 "largest bias error after start-up {:.3f} deg/s".format(worst))


def check_lost_frame(settings):
    """A lost frame and failed gyro reads barely change the result."""
    _, clean, _ = run(PROFILE, settings)
    _, lossy, _ = run(PROFILE, settings, drop=LOST_FRAME, failed=FAILED_READS)
    d_heading = abs(clean.filter.heading_fused - lossy.filter.heading_fused)
    d_pos = math.hypot(clean.x - lossy.x, clean.y - lossy.y)
    return check("lost frame", d_heading < 0.05 and d_pos < 0.002,
                 "fused heading differs by {:.4f} deg, position by {:.2f} mm".format(
                     d_heading, d_pos * 1000))


class FakeUart:
    """Bytes written by one side, read by the other, as busio.UART does."""

    def __init__(self):
        self.data = bytearray()

    @property
    def in_waiting(self):
        return len(self.data)

    def readinto(self, buf):
        n = min(len(buf), len(self.data))
        buf[:n] = self.data[:n]
        del self.data[:n]
        return n


def check_link_frame():
    """A telemetry frame packed as on the controller board reaches the pose fields."""
    uart = FakeUart()
    ctrl = Controller(link.Link(uart), timeout=0.5)
    sent = (65530, -12, 34567, 12.5, -3.25, 13.0, 0.0, 41.5, -7.25,
            2 ** 31 + 1234, link.GYRO_FAILED, 31.27)
    uart.data += link.make_frame(link.TELEMETRY, link.pack_telemetry(*sent))
    ctrl.poll()
    got = (ctrl.ms, ctrl.pos_left, ctrl.pos_right, ctrl.rpm_left, ctrl.rpm_right,
           ctrl.target_left, ctrl.target_right, ctrl.duty_left, ctrl.duty_right,
           ctrl.gyro_angle, ctrl.gyro_status, ctrl.temperature)
    expected = sent[:9] + (2 ** 31 + 1234 - 2 ** 32,) + sent[10:]
    return check("link frame", got == expected and ctrl.telemetry_count == 1,
                 "{} bytes per frame, fields arrive as sent (gyro angle wrapped to {})".format(
                     len(link.make_frame(link.TELEMETRY, link.pack_telemetry(*sent))), got[9]))


def compare_headings(settings):
    """Final heading error of the three headings against the truth."""
    robot, pose, log = run(PROFILE, settings, drop=LOST_FRAME, failed=FAILED_READS)
    f = pose.filter
    errors = {"encoder": f.heading_enc - robot.heading,
              "gyro": f.heading_gyro - robot.heading,
              "fused": f.heading_fused - robot.heading}
    for name, err in errors.items():
        print("    {:8s} heading error {:+7.2f} deg".format(name, err))
    print("    true pose x = {:.3f} m, y = {:.3f} m; fused pose x = {:.3f} m, y = {:.3f} m".format(
        robot.x, robot.y, pose.x, pose.y))
    # The bias drift (GYRO_DRIFT) lags the estimate by about drift x bias_tau
    # while driving, so a degree or two over a minute is expected here
    ok = abs(errors["fused"]) < 2.0 and abs(errors["fused"]) < abs(errors["encoder"]) / 10
    return log, check("fused heading", ok, "fused error {:+.2f} deg after {:.0f} s".format(
        errors["fused"], robot.t))


def main():
    results = [check_link_frame(), check_startup_bias(), check_scale()]
    calibrated = Settings()
    calibrated.gyro_scale = 1 / GYRO_SCALE_TRUE     # as if measure_gyro_scale.py was run
    print("Full profile, gyro_scale = {:.4f}:".format(calibrated.gyro_scale))
    log, ok = compare_headings(calibrated)
    results += [ok, check_slip(log), check_kidnap_bias(log), check_lost_frame(calibrated)]
    print("{} of {} checks passed".format(sum(results), len(results)))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
