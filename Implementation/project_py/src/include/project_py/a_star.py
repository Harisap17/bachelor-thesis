#!/usr/bin/env python3
import re
import rospy
import numpy as np

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from include.project_py.utilities import current_measurement, get_keypress, just_go, dt

# Message to inform user about velocity adjustments
msg = """
Press:
q/z : increase or decrease linear and angular velocity by 10%
w/x : increase or decrease linear velocity by 10%
e/c : increase or decrease angular velocity by 10%
CTRL-C to exit
"""

# Dictionary used to update the linear and angular velocities
velocity = {
    'q' : (1.1, 1.1),
    'z' : (0.9, 0.9),
    'w' : (1.1, 1.0),
    'x' : (0.9, 1.0),
    'e' : (1.0, 1.1),
    'c' : (1.0, 0.9)
}

# Function that translates a string '[int, int] to int, int
def string_to_pose (str):
    temp = re.findall(r'\d+', str)
    y, x = map(int, temp)

    return y, x

# Function that returns two array with the neighbours of the [x, y] cell (diagonal and horizontal and vertical)
def get_neighbours (x, y, value):
    find_x = np.array([0, -value, -value, -value, 0, value, value, value])
    find_y = np.array([value, value, 0, -value, -value, -value, 0, value])
    xneighbours = np.full(8, x) + find_x
    yneighbours = np.full(8, y) + find_y

    return xneighbours, yneighbours

# Creates a new OccupancyGrid.data that floods the existing map.data
def create_pseudo_map(data, width, height):
    temp = np.full((height * width), 0, dtype=np.int8)

    # Apply obstacles to neighbours 
    for y in range(0, height):
        for x in range(0, width):
            # If cell is occuppied neighbours to 3 cells occuppied
            if (data[y * width + x] != 0):
                nx, ny = get_neighbours(x, y, 3)
                for i in range(0, 8):
                    temp[ny[i] * width + nx[i]] = 100

    return temp

# Function that creates a path based on a dictionary that contains a pose and where its parent
def create_path(parent, gstr, sstr, map_msg):
    print('In create_path() is:', type(map_msg))
    # Calculate path list based on parent dictionary
    path = [gstr]
    node = gstr
    while node != sstr:
        node = parent[node]
        path.insert(0, node)

    # Create a ROS Path based on the list that was created before
    new_path = Path()
    new_path.header.frame_id = 'odom'
    for i, pose in enumerate(path):
        p = PoseStamped()
        p.header.frame_id = 'odom'
        p.header.seq = i
        y, x = string_to_pose(pose)
        p.pose.position.x =  x * map_msg.info.resolution + map_msg.info.origin.position.x
        p.pose.position.y =  y * map_msg.info.resolution + map_msg.info.origin.position.y
        p.pose.position.z = 0.0
        p.pose.orientation.x = 0.0
        p.pose.orientation.y = 0.0
        p.pose.orientation.z = 0.0
        p.pose.orientation.w = 1.0

        new_path.poses.append(p)

    return new_path

# if __name__ == '__main__':
#     end = [1.0, 1.0]
def a_star_algorithm(end):
    # Initialize ROS Publishers
    map_pub = rospy.Publisher('/pseudomap', OccupancyGrid, queue_size=10)
    path_pub = rospy.Publisher('/path_plan', Path, queue_size=10)

    # Get current map of the environment
    map_msg = rospy.wait_for_message('/map', OccupancyGrid, 10)
    map_dim_X = map_msg.info.width
    map_dim_Y = map_msg.info.height
    cell_size = map_msg.info.resolution

    # Creating a map that makes obstacles bigger so the path avoids them
    pseudomap = create_pseudo_map(map_msg.data, map_dim_X, map_dim_Y)
    print('Before changin msg.data is:', type(map_msg))
    map_msg.header.frame_id = 'odom'
    map_msg.data = pseudomap

    # Get current pose of the robot
    x_pos, y_pos, theta = current_measurement()

    # Set start pose
    start_pose = [int((y_pos - map_msg.info.origin.position.y) / cell_size), int((x_pos - map_msg.info.origin.position.x) / cell_size)]
    start_str = str(start_pose)

    # Set goal pose
    goal_pose = [int((end[1] - map_msg.info.origin.position.y) / cell_size), int((end[0] - map_msg.info.origin.position.x) / cell_size)]
    goal_str = str(goal_pose)

    # Defining Dictionaries
    g_cost = {}
    h_cost = {}
    f_cost = {}
    came_from = {}
    open_list = {}
    closed_list = {}

    # Initializing Dictionaries
    g_cost[start_str] = 0.0
    h_cost[start_str] = 0.0
    f_cost[start_str] = 0.0
    open_list[start_str] = 0.0
    came_from[start_str] = None

    while (1):
        # Find cell with minimum f_cost
        current_value = 1000000000
        current_index = ''
        open_list_keys = open_list.keys()
        for key in open_list_keys:
            value = open_list[key]
            if value < current_value:
                current_value = value
                current_index = key

        # Translate from string to integer
        y, x = string_to_pose(current_index)

        # Remove current index from the open list
        open_list.pop(current_index)

        # Add it to the closed list
        closed_list[current_index] = current_value

        # Check if goal has been reached
        if current_index == goal_str:
            print('Goal has been reached')
            break
        else:
            # Get neighbour cell poses
            neighbours_x, neighbours_y = get_neighbours(x, y, 1)
            
            # For each neighbour node
            for i in range(8):
                neighbour_pose = [neighbours_y[i], neighbours_x[i]]
                # Check if node is not out of bounds in the y-axis
                if (-1 < neighbour_pose[0] < map_dim_Y):
                    # Check if node is not out of bounds in the x-axis
                    if (-1 < neighbour_pose[1] < map_dim_X):
                        map_index = neighbour_pose[0] * map_msg.info.width + neighbour_pose[1]
                        # Check if it is an obstacle node
                        if (pseudomap[map_index] != 100):
                            # Check if it is not the starting node
                            if (neighbour_pose != start_pose):
                                neighbour_index = str(neighbour_pose)
                                # Check if it is a diagonal neighbour node and calculate g cost
                                if i % 2 != 0:
                                    g = g_cost[current_index] + 1.4
                                else:
                                    g = g_cost[current_index] + 1.0

                                # Calculate h and f costs of current node
                                dx = abs(goal_pose[0] - neighbour_pose[0])
                                dy = abs(goal_pose[1] - neighbour_pose[1])
                                h = abs(dx - dy) * 1.0 + min(dx, dy) * 1.4
                                f = g + h

                                # Check if there are obstacles in nearby neighbours and add a penalty
                                nx, ny = get_neighbours(neighbour_pose[1], neighbour_pose[0], 1)
                                for j in range(8):
                                    # Check if neighbour node is not out of bounds
                                    if (-1 < ny[j] < map_dim_Y and -1 < nx[j] < map_dim_X):
                                        k = ny[j] * map_dim_X + nx[j]
                                        if (pseudomap[k] != 0):
                                            if (j % 2 != 0):
                                                g = g + 14
                                            else:
                                                g = g + 10

                                # Check if node exists in closed list
                                closed = closed_list.get(neighbour_index, None)
                                if (closed == None):
                                    # Check if node exists in open list
                                    exists = open_list.get(neighbour_index, None)
                                    if (exists == None):
                                        # Add a new node to the list
                                        open_list[neighbour_index] = f
                                        g_cost[neighbour_index] = g
                                        h_cost[neighbour_index] = h
                                        f_cost[neighbour_index] = f
                                        came_from[neighbour_index] = current_index
                                    elif (exists > f):
                                        # Update shortest path to node
                                        open_list[neighbour_index] = f
                                        g_cost[neighbour_index] = g
                                        h_cost[neighbour_index] = h
                                        f_cost[neighbour_index] = f
                                        came_from[neighbour_index] = current_index

    # Reconstructing Path
    path_msg = create_path(came_from, goal_str, start_str, map_msg)

    # Initialize some loop parameters
    i = 10
    size = len(path_msg.poses)
    if (size < 11):
        i = size -1

    # Initialize velocity parameters
    Kv = 0.1
    Ka = 0.5

    # Print message to inform user about velocity bindings
    print(msg)
    while not rospy.is_shutdown():
        # Publish  map and path
        map_pub.publish(map_msg)
        path_pub.publish(path_msg)

        # Current goal node
        xpath = path_msg.poses[i].pose.position.x
        ypath = path_msg.poses[i].pose.position.y
        goalpath = [xpath, ypath]
        try:
            # Check if user updated velocities or ended program
            key = get_keypress()
            if (key in velocity.keys()):
                # Update velocities based on keypress
                Kv = Kv * velocity[key][0]
                Ka = Ka * velocity[key][1]
                print('linear velocity:', Kv, '\tangular velocity:', Ka)

            reached = just_go(goalpath, Kv, Ka)
            if (reached == True):
                # Current goal node has been reached, go to next
                if (i == size - 1):
                    break
                else:
                    i = i + 10
                # Check if index get out of bounds at the end
                if (i > size - 1):
                    i = size - 1
        except KeyboardInterrupt:
            # User ended program. Stop robot and terminate
            just_go([0, 0], 0, 0)
            print('Ctr+C was pressed. Stop moving...')
            break
    return 