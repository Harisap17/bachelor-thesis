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

robot_name = "/"
distance_threshold = 0.1

# Function that returns the ground truth of the pose of the robot
def current_measurement ():
    # Wait for ground truth message
    msg = rospy.wait_for_message("/gazebo/model_states", ModelStates, None)

    # Find robots index
    index = msg.name.index(robot_name)

    # X and Y axis pose of the robot
    x = msg.pose[index].position.x
    y = msg.pose[index].position.y

    # Calculate the yaw of the robot in radians
    qx = msg.pose[index].orientation.x
    qy = msg.pose[index].orientation.y
    qz = msg.pose[index].orientation.z
    qw = msg.pose[index].orientation.w
    orientation = (qx, qy, qz, qw)
    _, _, yaw = euler_from_quaternion(orientation)

    # Return ground truth of x-axis, y-axis and yaw
    return x, y, yaw

# Function that returns the difference between a give pose and the ground truth
def get_measurement (prev_x, prev_y, prev_t):
    # Get robots current ground truth
    x, y, t = current_measurement()

    # Calculate difference from previous to current
    dx = x - prev_x
    dy = y - prev_y
    dt = t - prev_t

    return dx, dy, dt

# Function that checks if angle is between [-π, π]
def angle_normalization (angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi

    return angle

# Function that returns the difference between a pose and a point
def difference_x_y_angle (start, end):
    delta_x = end[0] - start[0]
    delta_y = end[1] - start[1]
    target_angle = np.arctan2(delta_y, delta_x)
    delta_t = angle_normalization(target_angle - start[2])

    return delta_x, delta_y, delta_t

# Translates map axis to cell index
def pose_to_cell (axis, offset, cell_size):
    return int((axis - offset) / cell_size)

# Calculation of the Euclidean Distance
def euclidean_distance (dx, dy):
    return np.sqrt(np.square(dx) + np.square(dy))

# Function that returns two array with the neighbours of the [x, y] cell (diagonal and horizontal and vertical)
def get_neighbours (x, y, value):
    find_x = np.array([0, -value, -value, -value, 0, value, value, value])
    find_y = np.array([value, value, 0, -value, -value, -value, 0, value])
    xneighbours = np.full(8, x) + find_x
    yneighbours = np.full(8, y) + find_y

    return xneighbours, yneighbours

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

            if key.lower() == 's':  # Catch Ctrl+C to exit cleanly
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

# Function that publishes velocity values to the "/cmd_vel" topic.

def publish_twist (lx, az):
    # Declare ROS publisher for robot velocity
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

    # Create msg.
    msg = Twist()
    msg.linear.x = lx
    msg.linear.y = 0.0
    msg.linear.z = 0.0
    msg.angular.x = 0.0
    msg.angular.y = 0.0
    msg.angular.z = az

    # Publish message.
    pub.publish(msg)

# Function that moves the robot towards a point. If point is reached stop and return True
def just_go (goal, Kv, Ka):
    # Get robots pose.
    current = current_measurement()

    # Calculate the difference between robot's and goal's poses.
    dx, dy, dt = difference_x_y_angle(current, goal)

    # Calculate the Euclidean distance between robot's and goal's pose.
    distance_to_target = euclidean_distance(dx, dy)

    # Check if distance to goal is not smaller than the threshold
    if (distance_to_target > distance_threshold):
        # Move towards goal
        publish_twist(Kv, Ka * dt)

        # Return goal is not reached
        return False
    else:
        # Return goal is reached
        return True