#! /usr/bin/env python3
import rospy
import numpy as np

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from include.project_py.utilities import current_measurement, pose_to_cell, dt
from include.project_py.initializers import initialize_map

# Config parameters
map_size_x = 60.0 # m
map_size_y = 45.0 # m 
cell_size  = 0.05

map_dim_X = int(map_size_x/cell_size)
map_dim_Y = int(map_size_y/cell_size)

measurement_accuracy = 0.6 # Probability of a cell being occupied if we got a hit there
# -------------------------------------------------------------

# Calculate the log odds based on the hit probability
def initialize_log_odds():
    hit = np.log(measurement_accuracy / (1 - measurement_accuracy))
    miss = np.log((1 - measurement_accuracy) / measurement_accuracy)

    return hit, miss

def update_map_cell(x, y, data, odd):
    # Check if x and y are inbounds
    if 0 < x < map_dim_X and 0 < y < map_dim_Y:
        # Translate coordinates into a 1d index
        index = y * map_dim_X + x

        # Check if value is not exceeding 100 and create a problem
        if 0 < data[index] < 100:
            data[index] = data[index] + odd

if __name__== "__main__":

    # Initialize node
    rospy.init_node("Mapping",anonymous=True)

    rate = rospy.Rate(1/dt)

    # Define map msg and initialize with unknown occupancy(the map that will be published later)
    map = initialize_map(cell_size, map_dim_X, map_dim_Y, -20.0, -20.0, 50)
    data = np.array(map.data, dtype=float)

    # Define Publisher
    map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size = 10)

    # Define log odds
    log_hit, log_miss = initialize_log_odds()

    while not rospy.is_shutdown():
        # subscribe to odometry and lidar measurements (wait_for_message)
        scan_msg = rospy.wait_for_message("/scan", LaserScan, timeout=None)

        # Pose of robot (world frame)
        x_pos, y_pos, theta = current_measurement()
        
        # Translate position
        x_pos_t = pose_to_cell(x_pos, map.info.origin.position.x, cell_size=cell_size)
        y_pos_t = pose_to_cell(y_pos, map.info.origin.position.y, cell_size=cell_size)

        # Update Map
        angle = scan_msg.angle_min + theta
        for scan in scan_msg.ranges:
            if scan_msg.range_min < scan < scan_msg.range_max:
                # Calculate trigonometry
                cos = np.cos(angle)
                sin = np.sin(angle)

                # Translate the scan distance from float to number of cells
                distance_in_cells = int(scan / cell_size)

                # Ray cast on the map
                for j in range(distance_in_cells):
                    # Translate coorinates from float to index
                    x_j = int(x_pos_t + (j * cos))
                    y_j = int(y_pos_t + (j * sin))

                    # Update each cell based on hit or miss
                    if j < distance_in_cells - 1:
                        update_map_cell(x_j, y_j, data, log_miss)
                    else:
                        update_map_cell(x_j, y_j, data, log_hit)

            # Set the next scan angle
            angle = angle + scan_msg.angle_increment

        # Update old map with new
        map.data = data.astype(np.int8)

        # Publish map
        map_pub.publish(map)  
        rate.sleep()