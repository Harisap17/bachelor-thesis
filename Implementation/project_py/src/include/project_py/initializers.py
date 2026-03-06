#! /usr/bin/env python3
import numpy as np
from nav_msgs.msg import OccupancyGrid # for the odometry and occupancy grid

# Create an OccupancyGrid with each map cell equal to unknown and size 6m x 6m
def initialize_map (resolution, width, height, origin_x, origin_y, value):
    mapping = OccupancyGrid()
    mapping.header.frame_id = "odom"
    mapping.info.resolution = resolution
    mapping.info.width = width
    mapping.info.height = height
    mapping.info.origin.position.x = origin_x
    mapping.info.origin.position.y = origin_y
    mapping.info.origin.position.z = 0.0
    mapping.info.origin.orientation.x = 0.0
    mapping.info.origin.orientation.y = 0.0
    mapping.info.origin.orientation.z = 0.0
    mapping.info.origin.orientation.w = 1.0
    mapping.data = np.full(height * width, value, dtype=np.int8)

    return mapping

def initialize_particles (x1, x0, y1, y0, size):
    p = np.zeros((size, 3))
    p[:, 0] = np.random.uniform(x0, x1, size)
    p[:, 1] = np.random.uniform(y0, y1, size)
    p[:, 2] = np.random.uniform(-np.pi, np.pi, size)

    return p

def initialize_weights (value, size):
    return np.full((size), value)