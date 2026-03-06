#!/usr/bin/env python3
import sys
import tty
import math
import rospy
import select
import termios
import numpy as np

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion

from include.project_py.publishers import publish_twist

N = 2000
dt = 0.01
robot_name = '/'
distance_threshold = 0.05

# Returns an array of robots current position in x and y axis and it's rotation
def current_measurement ():
    msg = rospy.wait_for_message('/gazebo/model_states', ModelStates, None)
    index = msg.name.index(robot_name)

    x = msg.pose[index].position.x
    y = msg.pose[index].position.y

    qx = msg.pose[index].orientation.x
    qy = msg.pose[index].orientation.y
    qz = msg.pose[index].orientation.z
    qw = msg.pose[index].orientation.w

    orientation = (qx, qy, qz, qw)
    _, _, yaw = euler_from_quaternion(orientation)

    return x, y, yaw

def get_measurement (prev_x, prev_y, prev_t):
    x, y, t = current_measurement()
    dx = x - prev_x
    dy = y - prev_y
    dt = t - prev_t

    return dx, dy, dt

# Normalizes angle if it is not in [-pi, pi]
def angle_normalization (radians):
    pie = math.pi
    if radians > pie:
        radians = radians - (2 * pie)
    elif radians < -pie:
        radians = radians + (2 * pie)

    return radians

def difference_x_y_angle (start, end):
    delta_x = end[0] - start[0]
    delta_y = end[1] - start[1]
    target_angle = np.arctan2(delta_y, delta_x)
    delta_t = target_angle - start[2]

    return delta_x, delta_y, delta_t

def pose_to_cell (axis, offset, cell_size):
    return int((axis - offset) / cell_size)

# Calculation of the Euclidean Distance
def euclidean_distance (dx, dy):
    return np.sqrt(np.square(dx) + np.square(dy))

# Function that returns the key that was pressed from the keyboard or Ctr+C or Ctr+D to terminate
def get_keypress():
    # Save the terminal settings
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        # Set the terminal to raw mode
        tty.setraw(sys.stdin.fileno())

        # Use select to wait for input on stdin (non-blocking)
        if select.select([sys.stdin], [], [], 0.1)[0]:
            key = sys.stdin.read(1)

            # Restore the terminal to its original state before printing
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

            if key == '\x03':  # Catch Ctrl+C to exit cleanly
                raise KeyboardInterrupt
            elif key == '\x04':  # Catch Ctrl+D to exit
                print('Ctr+D pressed. Exiting program')
                exit()
            else:
                # print(f"Key pressed: {repr(key)}")
                tty.setraw(sys.stdin.fileno())
                return key

            # Switch back to raw mode after printing
            tty.setraw(sys.stdin.fileno())

    finally:
        # Restore the original terminal settings on exit
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

# Function that moves the robot towards a point. If point is reached stop and return True
def just_go (goal, Kv, Ka):
    # Gather and set important parameters.
    cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

    # Calculate distance from current pose to goal point
    current = current_measurement()
    dx, dy, dt = difference_x_y_angle(current, goal)
    distance_to_target = euclidean_distance(dx, dy)

    # Move the robot if gaol is not reached
    if (distance_to_target > distance_threshold):
        publish_twist(Kv * distance_to_target, Ka * dt, cmd_vel_pub)

        return False
    else:
        # Stop moving the robot
        publish_twist(0.0, 0.0, cmd_vel_pub)

        return True