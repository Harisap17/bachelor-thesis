#!/usr/bin/env python3
import rospy
import numpy as np
from copy import copy
import random

from include.project_py.initializers import initialize_particles, initialize_weights
from include.project_py.utilities import current_measurement, get_measurement, N, dt
from include.project_py.publishers import publish_posearray
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

def get_map():
    map_msg = rospy.wait_for_message('/map', OccupancyGrid, timeout=None)
    return map_msg

def update_particles(p, x, y, t):
    r = np.sqrt(x ** 2 + y **2)
    angle = p[:, 2] + t
    p[:, 0] = p[:, 0] + r * np.cos(angle)
    p[:, 1] = p[:, 1] + r * np.sin(angle)
    p[:, 2] = angle

    return p

def calculate_weight(p, map, laser):
    # map = OccupancyGrid()
    cell_size = map.info.resolution
    width = map.info.width
    height = map.info.height
    data = map.data

    # laser = LaserScan()
    distance_in_cells = int(laser.range_max / cell_size)

    s = 0.0
    x = int((p[0] - map.info.origin.position.x) / cell_size)
    y = int((p[1] - map.info.origin.position.y) / cell_size)

    step = laser.angle_increment
    angle = laser.angle_min + p[2]
    for z_t in laser.ranges:
        if laser.range_min < z_t < laser.range_max:
            cos = np.cos(angle)
            sin = np.sin(angle)
            for j in range(0, distance_in_cells):
                x_j = int(x + j * cos)
                y_j = int(y + j * sin)
                if not(0 < x_j < width and 0 < y_j < height):
                    break
                if data[y_j * width + x_j] >= 50:
                    break
            d_i = j * cell_size
            d_z = np.square(d_i - z_t)
            s = s + d_z
        angle = angle + step
    
    return np.sqrt(s)

# Calculate the weights based on the real distance and the particles distance.
# The smaller the difference the greater weight
def update_weights(p, map, scan):
    real = np.sum(scan.ranges)
    # map = OccupancyGrid()
    x0 = map.info.origin.position.x
    y0 = map.info.origin.position.y
    width = map.info.width
    height = map.info.height
    resolution = map.info.resolution

    differences = np.zeros(N)
    for i in range(N):
        x_i = int((p[i, 0] - x0) / resolution)
        y_i = int((p[i, 1] - y0) / resolution)

        while not (0 < x_i < width and 0 < y_i < height):
            # print("Out of bounds")
            p[i, 0] = random.uniform(-2.40, 2.40)
            p[i, 1] = random.uniform(-2.40, 2.40)
            x_i = int((p[i, 0] - x0) / resolution)
            y_i = int((p[i, 1] - y0) / resolution)

        differences[i] = calculate_weight(p[i], map, scan)
    w = 1 / (differences + 1)
    w = w / np.sum(w)

    return w

# Perform low variance resampling based on the weights of each particle
def low_variance_resampling(p, w):
    # Perform low variance resampling
    resampled_particles = []

    # Step 1: Compute the cumulative sum of weights
    cumulative_sum = np.cumsum(w)
    cumulative_sum[-1] = 1.0  # Ensure sum is exactly 1.0 to avoid round-off errors

    # Step 2: Generate a random number to initialize the resampling
    r = random.uniform(0, 1/N)

    # Step 3: Initialize the index and start the resampling loop
    i = 0
    for m in range(N):
        U = r + m / N
        while U > cumulative_sum[i]:
            i += 1

        temp = []
        temp.append(p[i, 0] + random.uniform(-0.01, 0.01))
        temp.append(p[i, 1] + random.uniform(-0.01, 0.01))
        temp.append(p[i, 2] + random.uniform(-0.01, 0.01))
        resampled_particles.append(temp)

    return np.array(resampled_particles)

if __name__ == "__main__":
    # Initialize node
    rospy.init_node('Particle_filter', anonymous=True)

    # ROS refresh rate
    rate = rospy.Rate(1/dt) # hz

    # Create height map for the workspace. Dimension -> (8/resolution,15/resolution)
    map_msg = get_map()

    # This publisher will publish your results
    pub = rospy.Publisher('/particle_filter', PoseArray, queue_size=1)

    # Define particles
    # particles = ***

    # Initialize particles
    particles = initialize_particles(2.40, -2.40, 2.40, -2.40, N)

    # Initialize weights
    weights = initialize_weights(1/N, N)

    # ** Do not change **
    # prev_x,prev_y are ground truth you can not use them in your code, it's for internal calculation
    prev_x, prev_y, prev_t = current_measurement()
    # particles[0][0] = prev_x
    # particles[0][1] = prev_y 
    # particles[0][2] = prev_t
    # -----------------------------------------------------------------------
    while not rospy.is_shutdown():
        # Measurements.
        dx, dy, dt = get_measurement(prev_x, prev_y, prev_t)
        prev_x = prev_x + dx
        prev_y = prev_y + dy
        prev_t = prev_t + dt

        # Update particles
        particles = update_particles(copy(particles), dx, dy, dt)

        # Compute weights. Figure out a metric that will give penalty to particle_i(x_i,y_i)
        scan_msg = rospy.wait_for_message('/scan', LaserScan, timeout=None)
        weights = update_weights(particles, copy(map_msg), copy(scan_msg))

        # Resampling step
        particles = low_variance_resampling(copy(particles), copy(weights))

        # Publish Particles
        publish_posearray(copy(particles), N, pub=pub)

        rate.sleep()
