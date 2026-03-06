#!/usr/bin/env python3
import rospy
# For mapping with known poses
from nav_msgs.msg import OccupancyGrid
# For particle filter
from geometry_msgs.msg import Pose, PoseArray
from tf.transformations import quaternion_from_euler
# For no obstacle avoidance
from geometry_msgs.msg import Twist
# For path planning
# For obstacle avoidance

def publish_occupancygrid(x, y, width, height, resolution, data, pub):
    mapping = OccupancyGrid()
    mapping.header.frame_id = 'odom'
    mapping.header.stamp = rospy.Time.now()
    mapping.info.width = width
    mapping.info.height = height
    mapping.info.resolution = resolution
    mapping.info.origin.position.x = x
    mapping.info.origin.position.y = y
    mapping.info.origin.position.z = 0.0
    mapping.info.origin.orientation.x = 0.0
    mapping.info.origin.orientation.y = 0.0
    mapping.info.origin.orientation.z = 0.0
    mapping.info.origin.orientation.w = 1.0
    mapping.data = data

    pub.publish(mapping)

def publish_posearray(base, N, pub):
    array = PoseArray()
    array.header.frame_id = 'map'
    array.header.stamp = rospy.Time.now()

    for i in range(N):
        p = Pose()
        p.position.x = base[i][0]
        p.position.y = base[i][1]
        p.position.z = 0.0

        q = quaternion_from_euler(0.0, 0.0, base[i][2])
        p.orientation.x = q[0]
        p.orientation.y = q[1]
        p.orientation.z = q[2]
        p.orientation.w = q[3]

        array.poses.append(p)

    pub.publish(array)


def publish_twist (linear_x, angular_z, pub):
    twist = Twist()
    twist.linear.x = linear_x
    twist.linear.y = 0.0
    twist.linear.z = 0.0
    twist.angular.x = 0.0
    twist.angular.y = 0.0
    twist.angular.z = angular_z

    pub.publish(twist)