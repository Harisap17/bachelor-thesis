#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from include.project_py.utilities import current_measurement, difference_x_y_angle, euclidean_distance
from include.project_py.publishers import publish_twist

distance_threshold = 0.05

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