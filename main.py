#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, UltrasonicSensor)
from pybricks.parameters import Port, Button
from pybricks.tools import wait, StopWatch
import math


# Constants
WHEEL_DIAMETER = 0.056
WHEEL_RADIUS = WHEEL_DIAMETER / 2
AXLE_LENGTH = 0.092
RADIAN_CONVERSION = 180 / math.pi
TO_WALL_SPEED = 10 * RADIAN_CONVERSION
BACKUP_SPEED = (.20 / .056) * RADIAN_CONVERSION
FOLLOW_WALL_SPEED = 2 * RADIAN_CONVERSION
RIGHT_TURN_AV = 1.29 * (math.pi / 4) * (AXLE_LENGTH / (2 * WHEEL_RADIUS)) * RADIAN_CONVERSION
TARGET_DISTANCE_FROM_WALL = 0.14
MAX_SPEED = 4 * math.pi * RADIAN_CONVERSION


# Global Variables
x_cor = 0
y_cor = 0
heading = 0
goal_x = 0
goal_y = 0

# EV3 objects
ev3 = EV3Brick()
motor_right = Motor(Port.C)
motor_left = Motor(Port.B)
ultrasonic_sensor = UltrasonicSensor(Port.S2)
bump_sensor = TouchSensor(Port.S1)


# Util Functions
def wait_for_center_button():
    while True:
        pressed_buttons = ev3.buttons.pressed()
        if Button.CENTER in pressed_buttons:
            break


def print_position(x, y, theta, dtheta):
    ev3.screen.clear()
    # convert any angle to between [0,360deg]. theta can be any real number, need to get norm_theta in [0, 2pi) so remove negative rotations
    theta_deg = theta * RADIAN_CONVERSION
    dtheta_deg = dtheta * RADIAN_CONVERSION
    theta_deg = theta_deg % 360
    theta_deg = theta_deg + 360 if theta_deg < 0 else theta_deg
    ev3.screen.print("X: {:.2f} m".format(x) + "\nY: {:.2f} m".format(y) + "\nTheta: {:.2f} deg".format(theta_deg) + "\ndTheta: {:.2f} deg".format(dtheta_deg))
 
def compute_x_y_position_change(wL_deg_s, wR_deg_s, dt):
    r = WHEEL_RADIUS
    L = AXLE_LENGTH
 
    # Convert wheel speeds to rad/s
    wL = wL_deg_s / RADIAN_CONVERSION
    wR = wR_deg_s / RADIAN_CONVERSION
 
    # Arc lengths traveled by each wheel over dt
    v_l = r * wL
    v_r = r * wR
 
    # Heading change and straight-line check
    dtheta = dt * (v_r - v_l) / L
    eps = 1e-12
 
    if abs(dtheta) < eps:
        # Straight motion
        s = 0.5 * (v_r + v_l) * dt
        x_prime = x_cor + s * math.cos(theta)
        y_prime = y_cor + s * math.sin(theta)
        theta_prime = theta
        x_cor = x_prime
        y_cor = y_prime
        heading = theta_prime
        return
 
    # General arc motion about ICC
    R = (L / 2.0) * (v_l + v_r) / (v_r - v_l)
    ICC_x = x_cor - R * math.sin(theta)
    ICC_y = y_cor + R * math.cos(theta)
 
    x_prime = (math.cos(dtheta) * (x_cor - ICC_x) - math.sin(dtheta) * (y_cor - ICC_y)) + ICC_x
    y_prime = (math.sin(dtheta) * (x_cor - ICC_x) + math.cos(dtheta) * (y_cor - ICC_y)) + ICC_y
 
    theta_prime = theta + dtheta
 
    x_cor = x_prime
    y_cor = y_prime
    heading = theta_prime


def follow_wall():
    now = clock.time()
    dt = max((now - last_ms) / 1000.0, 0.001)  # seconds
    last_ms = now
    buffer_time += dt
    # Resets total degrees the motors have turned so far
    motor_left.reset_angle(0)
    motor_right.reset_angle(0)

    # Previous recorded distance from wall
    prev_distance_from_wall = ultrasonic_sensor.distance() / 1000

    rotations_for_10cm = (0.1 / (math.pi * WHEEL_DIAMETER)) * 360

    motor_left.run_time(rotations_for_10cm, 1000, wait=False)
    motor_right.run_time(rotations_for_10cm, 1000, wait=True)

    kp = 400                
    ki = 0.0         
    kd = 120.0               
    i_min, i_max = -200.0, 200.0
    pid_i = 0.0
    last_error = 0.0

    clock = StopWatch()
    last_ms = clock.time()
    buffer_time = 0

    accumulated_turn = 0

    while True:
        const curr_distance_from_wall = ultrasonic_sensor.distance() / 1000  #
        if bump_sensor.pressed():
            motor_left.run_time(-(0.03 / WHEEL_DIAMETER) * RADIAN_CONVERSION, 750, wait=False)
            motor_right.run_time(-(0.03 / WHEEL_DIAMETER) * RADIAN_CONVERSION, 2000)
            continue
            
        # --- PID correction ---
        error = TARGET_DISTANCE_FROM_WALL - curr_distance_from_wall
        # integral with clamp
        pid_i += error * dt
        if pid_i > i_max: pid_i = i_max
        if pid_i < i_min: pid_i = i_min
        # derivative on error
        d_err = (error - last_error) / dt
        last_error = error

        correction = kp * error + ki * pid_i + kd * d_err  # deg/s output target
        # -----------------------------------------------------

        correction_deg_from_center = correction * RADIAN_CONVERSION

        left_speed = FOLLOW_WALL_SPEED + correction
        right_speed = FOLLOW_WALL_SPEED - correction

        max_speed = 360  # about 2 rotations/s
        left_speed = max(min(left_speed, max_speed), -max_speed)
        right_speed = max(min(right_speed, max_speed), -max_speed)

        compute_x_y_position_change(left_speed, right_speed, dt)

        motor_left.run(left_speed)
        motor_right.run(right_speed)

        wait(150)
        ev3.screen.clear()
        
        if buffer_time >= 10000 and y_cor == goal_y:
            motor_left.stop()
            motor_right.stop()
            ev3.speaker.beep()
            break

        if Button.CENTER in ev3.buttons.pressed():
            ev3.speaker.beep()
            motor_left.stop()
            motor_right.stop()
            break


# Starts robot on button press
wait_for_center_button()
ev3.speaker.beep()

# Runs robot till wall until bumped
motor_left.reset_angle(0)
motor_right.reset_angle(0)
motor_right.run_time(TO_WALL_SPEED, 30_000, wait=False)
motor_left.run_time(TO_WALL_SPEED, 30_000, wait=False)

while not bump_sensor.pressed():
    wait(5)

motor_right.stop()
motor_left.stop()
forward_distance = motor_right.angle() * RADIAN_CONVERSION * WHEEL_RADIUS
y_cor += forward_distance
ev3.screen.clear()
ev3.screen.print(y_cor)
wait(3000)

# Backs up robot after bump
motor_left.reset_angle(0)
motor_right.reset_angle(0)
motor_right.run_time(-BACKUP_SPEED, 2_000, wait=False)
motor_left.run_time(-BACKUP_SPEED, 2_000)
backward_distance = motor_right.angle() * RADIAN_CONVERSION * WHEEL_RADIUS
y_cor -= backward_distance
ev3.screen.print(y_cor)
wait(3000)

goal_y = y_cor

# Turns robot right 90 degrees
motor_right.run_time(-RIGHT_TURN_AV, 2_000 + 200, wait=False)
motor_left.run_time(RIGHT_TURN_AV, 2_000 + 200)
wait(500)
heading -= 90 * RADIAN_CONVERSION

follow_wall()
