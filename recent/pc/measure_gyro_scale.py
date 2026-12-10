# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
Calibrate the gyro scale: turn the robot a known number of full turns and
compare with the turn the gyro reports.

    python measure_gyro_scale.py --turns 10 --host 192.168.4.1

Put a piece of tape on the floor at the middle of the robot's front edge.
Leave the robot still until the script says the bias is measured. The robot
then spins to the left (counter-clockwise) the given number of turns by its
encoders and stops close to the mark, a few degrees off. Lift it, turn it in
the air until the middle of its front edge is exactly over the tape again,
put it down and press Enter. The gyro counts the whole turn, the spins and
your correction, which together are exactly the given number of turns.

Don't turn the robot by hand on the floor: turning the wheels by hand makes
the motors work as generators. The script prints the new gyro_scale and can
apply and save it.
"""
import argparse

from rw1_client import Robot, RobotError

SCALE_TOLERANCE = 0.03   # the MPU-6050 datasheet's scale factor tolerance, +-3%


def new_scale(scale, gyro_turn, true_turn):
    """The gyro_scale that makes the gyro report the true turn (as in wifi/lib/heading_filter.py)."""
    return scale * true_turn / gyro_turn


def measure(robot, turns):
    """Return the turn the gyro reported, deg, while the user turns the robot."""
    print("Keep the robot still: measuring the gyro bias...")
    robot.wait_for_gyro()
    start = robot.sample["heading_gyro"]
    robot.wait_for_enter("Bias measured. Press Enter, and the robot spins {} times to the "
                         "left. Keep your hand near STOP. ".format(turns))
    robot.turn_angle(360.0 * turns, heading="encoder")
    robot.wait_for_enter("Lift the robot, turn it in the air until the middle of its front "
                         "edge is exactly over the pen line on the tape, put it down, then press Enter: ")
    return robot.sample["heading_gyro"] - start


def check(scale, measured, true_turn):
    """Print what the result means. Return True if it's usable."""
    if measured < 0:
        print("The gyro counted a right turn: set GYRO_SIGN to -1 and run this again.")
        return False
    print("The gyro reported {:.1f} deg for {:.0f} deg ({:+.2%}).".format(
        measured, true_turn, measured / true_turn - 1))
    # The sensor's own error, without the gyro_scale already applied
    sensor_error = measured / scale / true_turn - 1
    if abs(sensor_error) > SCALE_TOLERANCE:
        print("That's more than the datasheet's 3%: check that the robot ended exactly "
              "on the tape, the right way round, and that the module lies flat.")
        return False
    return True


def main():
    parser = argparse.ArgumentParser(description="Calibrate the gyro scale with full turns against a mark on the floor.")
    parser.add_argument("--host", default="rw-1.local")
    parser.add_argument("--turns", type=int, default=10)
    args = parser.parse_args()

    with Robot(args.host).connect() as robot:
        scale = robot.params()["wifi_board"]["gyro_scale"]["value"]
        true_turn = 360.0 * args.turns
        try:
            measured = measure(robot, args.turns)
        except RobotError as error:
            print(error)
            return
        if not check(scale, measured, true_turn):
            return
        result = round(new_scale(scale, measured, true_turn), 4)
        print('New gyro_scale: {} (was {}). For wifi/settings.toml: GYRO_SCALE="{}"'.format(
            result, scale, result))
        answer = robot.wait_for_enter("Apply and save it on the robot now? [y/N] ")
        if answer.strip().lower() == "y":
            robot.set_params(wifi_board={"gyro_scale": result})
            robot.save_params("wifi_board")
            print("Saved.")


if __name__ == "__main__":
    main()
