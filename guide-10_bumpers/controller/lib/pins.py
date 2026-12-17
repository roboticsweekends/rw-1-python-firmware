# SPDX-FileCopyrightText: 2026 Robotics Weekends
# SPDX-License-Identifier: MIT
"""
RW-1 pin map for the Cytron Motion 2350 Pro.

All scripts import their pins from here, so a wiring change is made in one place.
The motor pins are the board's M1 and M2 channels.
"""
import board

# Motor driver channels: M1 = left motor, M2 = right motor
MOTOR_LEFT_PWM_FWD = board.GP9
MOTOR_LEFT_PWM_BWD = board.GP8
MOTOR_RIGHT_PWM_FWD = board.GP10
MOTOR_RIGHT_PWM_BWD = board.GP11

# Encoder channels. A and B must be two consecutive GPIOs (rotaryio uses the
# RP2350's PIO). Swapping A and B reverses the count direction.
ENCODER_LEFT_A = board.GP1
ENCODER_LEFT_B = board.GP0
ENCODER_RIGHT_A = board.GP2
ENCODER_RIGHT_B = board.GP3

# Serial link to the Wi-Fi board (guide 7), on servo ports 4 and 5.
# GP4 and GP5 are the RP2350's UART1 TX and RX.
LINK_TX = board.GP4
LINK_RX = board.GP5

# GY-521 gyro on the Maker port (guide 9).
# board.SDA and board.SCL are GP16 and GP17, the RP2350's I2C0.
IMU_SDA = board.SDA
IMU_SCL = board.SCL

# Bumper switches (guide 10) on the GPIO breakout. Each switch's C pin goes to
# the signal pin (S) and its NO pin to the pin's ground (G); the pin's internal
# pull-up holds it high while the bumper is free. GP29 is left free: it
# doubles as the VIN measurement input.
BUMPER_LEFT = board.GP26
BUMPER_CENTER = board.GP27
BUMPER_RIGHT = board.GP28
