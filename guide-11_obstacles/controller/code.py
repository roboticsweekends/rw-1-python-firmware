# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
RW-1 controller board: hold the wheel speeds the Wi-Fi board asks for over
the serial link, read the gyro, the accelerometer and the bumper switches,
and send back telemetry. Stops the wheels at a hit (guide 11) and when
the link goes quiet. Runs lib/updater.py instead during a code update.
"""
import time

import busio
import microcontroller

import bumpers
import imu
import link
import pins
import updater
import updates
from bump_stop import BumpStop
from config import RobotConfig
from ticker import Ticker
from wheels import Wheels

FIRMWARE = "guide-11"
NS_PER_MS = 1_000_000
STATS_PERIOD_NS = 5_000_000_000    # report the longest pass every 5 s


def send_hello(cfg, lnk, gyro):
    """Introduce this board. boot=1: boot.py is there, so code updates over Wi-Fi work."""
    lnk.send_text({"cmd": "hello", "fw": FIRMWARE, "period_ms": cfg.control_period_ms,
                   "boot": 1 if updates.exists("boot.py") else 0,
                   "imu": gyro.chip or "none"})


def send_stats(lnk, gyro, pass_max_ns):
    """
    Send the longest pass of the last few seconds and the gyro read errors to
    the Wi-Fi board. No print() here: it can stall the wheel loop.
    """
    lnk.send_text({"cmd": "stats", "pass_max_ms": round(pass_max_ns / NS_PER_MS, 2),
                   "gyro_errors": gyro.errors})


def handle_text(pairs, cfg, wheels, gyro, lnk):
    """Answer a TEXT frame from the Wi-Fi board."""
    cmd = pairs.pop("cmd", "")
    if cmd == "hello":
        send_hello(cfg, lnk, gyro)
        return
    if cmd == "update":
        # Restart into the updater (boot.py makes the drive writable)
        wheels.stop()
        print("Code update: restarting into the updater")
        updates.request()
        time.sleep(0.05)
        microcontroller.reset()

    reply = {"cmd": "params"}
    if cmd == "set":
        errors = []
        for name, text in pairs.items():
            error = cfg.set(name, text)
            if error:
                errors.append("{}:{}".format(name, error))
        wheels.apply_settings()
        gyro.apply_settings()
        if errors:
            reply["errors"] = ",".join(errors)
    elif cmd == "save":
        try:
            cfg.save()
        except ValueError:
            reply["errors"] = "save:failed"
    elif cmd == "reset":
        cfg.reset()
        wheels.apply_settings()
        gyro.apply_settings()
    elif cmd != "get":
        lnk.send_text({"cmd": "error", "unknown": cmd or "none"})
        return
    # "get", and the answer to "set", "save" and "reset": all settings
    reply.update(cfg.to_pairs())
    reply["saved"] = ",".join(cfg.saved) or "-"
    reply["live"] = ",".join(cfg.live_names())
    lnk.send_text(reply)


def main():
    cfg = RobotConfig()
    print("RW-1 controller board,", FIRMWARE)
    print(cfg)
    if cfg.saved:
        print("Saved from the web page:", ", ".join(cfg.saved))

    uart = busio.UART(pins.LINK_TX, pins.LINK_RX, baudrate=cfg.link_baud,
                      timeout=0, receiver_buffer_size=1024)
    lnk = link.Link(uart)
    if updates.take():
        updater.run(lnk)          # never returns: resets when done
    wheels = Wheels(cfg)
    gyro = imu.Gyro(cfg)
    gyro.start()
    bumper = bumpers.Bumpers()
    bump_stop = BumpStop()
    ticker = Ticker(cfg.control_period_ms * NS_PER_MS)

    # Tell the Wi-Fi board we (re)started, so it reads our settings again
    send_hello(cfg, lnk, gyro)

    last_targets = time.monotonic_ns()
    stopped = True            # no targets yet: motors off
    want_left = want_right = 0.0   # newest wheel targets from the Wi-Fi board, RPM
    passes = 0
    pass_max = 0              # longest pass since the last stats report, ns
    next_stats = last_targets + STATS_PERIOD_NS

    try:
        while True:
            dt = ticker.wait()
            start = time.monotonic_ns()

            # Read: every frame that arrived since the last pass
            while True:
                frame = lnk.poll()
                if frame is None:
                    break
                ftype, payload = frame
                if ftype == link.TARGETS:
                    want_left, want_right = link.unpack_targets(payload)
                    last_targets = start
                    stopped = False
                elif ftype == link.STOP:
                    wheels.stop()
                    want_left = want_right = 0.0
                    stopped = True
                elif ftype == link.TEXT:
                    handle_text(link.unpack_text(payload), cfg, wheels, gyro, lnk)

            # Watchdog: the Wi-Fi board went quiet, stop the motors
            if not stopped and start - last_targets > cfg.link_timeout * 1e9:
                wheels.stop()
                want_left = want_right = 0.0
                stopped = True
                lnk.send_text({"cmd": "event", "name": "timeout"})

            # Bumpers: the press and release events since the last pass
            bumper.update()

            # Bump stop: a hit holds the wheels right here, in this pass
            held = bump_stop.check(bumper.state | bumper.hits, want_left, want_right)
            if held and cfg.bump_stop:
                wheels.set_targets(0, 0)
            else:
                wheels.set_targets(want_left, want_right)

            # Gyro: right before the encoders, so both measure the same moment
            gyro.read()

            # Control: measure, compare and correct, drive
            wheels.update(dt)

            # Report
            passes += 1
            if passes >= cfg.telemetry_every:
                passes = 0
                duty_left, duty_right = wheels.duty_percent()
                lnk.send(link.TELEMETRY, link.pack_telemetry(
                    start // NS_PER_MS,
                    wheels.encoders.position_left, wheels.encoders.position_right,
                    wheels.rpm_left, wheels.rpm_right,
                    wheels.target_left, wheels.target_right,
                    duty_left, duty_right,
                    gyro.angle, gyro.status, gyro.temperature,
                    gyro.accel_x, gyro.accel_y, gyro.accel_z,
                    bumper.take_hits()))

            # Timing: the longest pass, reported every few seconds
            end = time.monotonic_ns()
            pass_max = max(pass_max, end - start)
            if end >= next_stats:
                send_stats(lnk, gyro, pass_max)
                pass_max = 0
                next_stats = end + STATS_PERIOD_NS

    finally:
        wheels.stop()


main()
