#include <ros/ros.h>

/* Import your messages */
#include <sensor_msgs/LaserScan.h> // for the scan
#include <nav_msgs/OccupancyGrid.h> // for the odometry and occupancy grid
#include "include/project_cpp/initializers.h"
#include "include/project_cpp/utilities.h"

using namespace std;
using namespace nav_msgs;
using namespace sensor_msgs;

/* Config parameters */
float map_size_x = 60.0; // m
float map_size_y = 45.0; // m
float cell_size = 0.05;

int map_dim_X = int(map_size_x / cell_size);
int map_dim_Y = int(map_size_y / cell_size);

float measurement_accuracy = 0.6; // Probability of a cell being occupied if we got a hit
// -------------------------------------------------------------

float log_hit = log(measurement_accuracy / (1 - measurement_accuracy));
float log_miss = log((1 - measurement_accuracy) / measurement_accuracy);

OccupancyGrid update_map (int x_pos_T, int y_pos_T, float theta, OccupancyGrid map, vector<float>& data) {
    LaserScan scan_msg;
    float angle, scan, c, s, odd;
    int i, j, distance_in_cells, x_j, y_j, index;

    scan_msg = *(ros::topic::waitForMessage<LaserScan>("/scan", ros::Duration(10)));
    angle = scan_msg.angle_min + theta;
    for (i = 0; i < scan_msg.ranges.size(); i++) {
        scan = scan_msg.ranges[i];
        if (scan_msg.range_min < scan && scan < scan_msg.range_max) {
            /* Calculate Trigonometry */
            c = cos(angle);
            s = sin(angle);

            /* Translate the scan distance from float to number of cells */
            distance_in_cells = int(scan / cell_size);

            /* Ray cast on the map */
            for (j = 0; j < distance_in_cells; j++) {
                /* Translate coordinates from float to cell */
                x_j = (int) (x_pos_T + (j * c));
                y_j = (int) (y_pos_T + (j * s));

                /* Update each cell based on hit or miss */
                if (j < distance_in_cells - 2) {
                    odd = log_miss;
                } else {
                    odd = log_hit;
                }

                /* Check if x and y are inbounds */
                if (0 < x_j && x_j < map_dim_X && 0 < y_j && y_j < map_dim_Y) {
                    /* Translate coordinates into a 1D index */
                    index = y_j * map_dim_X + x_j;

                    /* Check if value is not exceeding 100 and create problems */
                    if (0 < data[index] && data[index] < 100) {
                        data[index] = data[index] + odd;
                        map.data[index] = (int8_t) (data[index]);
                    }
                }
            }
        }
        // Set the next scan angle
        angle = angle + scan_msg.angle_increment;
    }

    return map;
}

int main(int argc, char* argv[]) {
    int x_pos_T, y_pos_T;
    float x_pos, y_pos, theta;
    vector<float> data;
    OccupancyGrid map;

    /* Initialize node */
    ros::init(argc, argv, "Mapping", ros::init_options::AnonymousName);
    
    ros::NodeHandle nh;
    
    ros::Rate rate(1 / dt);

    data.assign(map_dim_Y * map_dim_X, 50.0);

    /* Define map msg and initialize with unknown occupancy(the map that will be published later) */
    map = initialize_map(cell_size, map_dim_X, map_dim_Y, -20.0, -20.0, 50);

    ros::Publisher map_pub = nh.advertise<OccupancyGrid>("/map", 10);

    while(ros::ok()) {
        /* Pose of the robot (world frame) based on ground truth */
        current_measurement(&x_pos, &y_pos, &theta);

        /* Translate position into map cells */
        x_pos_T = (x_pos - map.info.origin.position.x) / cell_size;
        y_pos_T = (y_pos - map.info.origin.position.y) / cell_size;

        /* Update current map */
        map = update_map(x_pos_T, y_pos_T, theta, map, data);

        /* Publish current map */
        map.header.stamp = ros::Time::now();
        map_pub.publish(map);

        rate.sleep();
    }

    return 0;
}