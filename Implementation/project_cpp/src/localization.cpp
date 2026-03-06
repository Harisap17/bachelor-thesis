#include <iostream>
#include <cstdlib> // srand(), rand()
#include <ctime> // time()
#include <cmath> // for M_PI constant
#include <vector>

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <gazebo_msgs/ModelStates.h>

#include "include/project_cpp/utilities.h"
#include "include/project_cpp/publishers.h"
#include "include/project_cpp/initializers.h"

using namespace std;
using namespace nav_msgs;
using namespace sensor_msgs;
using namespace geometry_msgs;

float ERROR = 0.01;

/* Function that gets and returns the map of the environment as an OccupancyGrid*/
OccupancyGrid get_map() {
    return *(ros::topic::waitForMessage<OccupancyGrid>("/map", ros::Duration(10)));
}

/* Motion updatea each particle */
void update_particles(float p[][3], float dx, float dy, float dr) {
    int i;
    float distance, angle;

    distance = sqrt((dx * dx) + (dy * dy));
    for (i = 0; i < N; i++) {
        angle = p[i][2] + dr;
        p[i][0] = p[i][0] + distance * cos(angle);
        p[i][1] = p[i][1] + distance * sin(angle);
        p[i][2] = angle;
    }
}

/* Calculate particle's weight */
float calculate_weight(float p[], OccupancyGrid map_msg, LaserScan laser) {
    int distance_in_cells;
    float s;
    int x, y;
    float angle, zt;
    int length, i, j;
    float cos, sin;
    int x_j, y_j;
    float d_i, d_z;

    /* Max range of laser scan */
    distance_in_cells = int(laser.range_max / map_msg.info.resolution);

    s = 0.0;
    /* Translate the position of the particle into map cell number */
    x = (int) ((p[0] - map_msg.info.origin.position.x) / map_msg.info.resolution);
    y = (int) ((p[1] - map_msg.info.origin.position.x) / map_msg.info.resolution);

    /* Loop for each laser measurement */
    angle = laser.angle_min + p[2];
    length = laser.ranges.size();
    for (i = 0; i < length; i++) {
        zt = laser.ranges[i];
        /* Check if measurement is inbounds */
        if (laser.range_min < zt && zt < laser.range_max) {
            /* From particle's pose raycast towards that angle */
            cos = std::cos(angle);
            sin = std::sin(angle);
            for (j = 0; j < distance_in_cells; j++) {
                x_j = (int) (x + j * cos);
                y_j = (int) (y + j * sin);

                /* If out of bounds is reached return current measurement*/
                if (!(0 < x_j && x_j < map_msg.info.width && 0 < y_j && y_j < map_msg.info.height)){
                    /* Penalty for out of bounds */
                    d_i = laser.range_max;
                    break;
                }

                /* If obstacle is found return its distance from the particle */
                if (map_msg.data[y_j * map_msg.info.width + x_j] >= 50) {
                    d_i = (float) (j) * map_msg.info.resolution;
                    break;
                }
            }
            /* Translate distance from cells to real */
            // d_i = (float) (j) * map_msg.info.resolution;

            /* Compare real measurement from particle's raycast*/
            d_z = d_i - zt;

            /* Add them to a total */
            s = s + d_z * d_z;
        }
        angle = angle + laser.angle_increment;
    }

    return sqrt(s);
}

void update_weights(float p[][3], float w[], OccupancyGrid map_msg) {
    int i;
    int x_i, y_i;
    float differences[N];
    float sum_weights;
    float value;
    LaserScan scan;

    srand(time(NULL));
    /* Get current laser message */
    scan = *(ros::topic::waitForMessage<LaserScan>("/scan", ros::Duration(10)));
    sum_weights = 0.0;

    /* Loop for each particle */
    for (i = 0; i < N; i++) {
        /* Translate the position of the particle into map cell number */
        x_i = (int) ((p[i][0] - map_msg.info.origin.position.x) / map_msg.info.resolution);
        y_i = (int) ((p[i][1] - map_msg.info.origin.position.y) / map_msg.info.resolution);

        /* Check if particle is out of bounds and create a random one */
        while(!((0 < x_i && x_i < map_msg.info.width) && (0 < y_i && y_i < map_msg.info.height))) {
            p[i][0] = ((float)rand() / RAND_MAX) * (XBOUNDS - (_XBOUNDS)) + (_XBOUNDS);
            p[i][1] = ((float)rand() / RAND_MAX) * (YBOUNDS - (_YBOUNDS)) + (_YBOUNDS);
            p[i][2] = ((float)rand() / RAND_MAX) * (M_PI - (-M_PI)) + (-M_PI);

            x_i = (int) ((p[i][0] - map_msg.info.origin.position.x) / map_msg.info.resolution);
            y_i = (int) ((p[i][1] - map_msg.info.origin.position.y) / map_msg.info.resolution);
        }

        /* Get particle's weight */
        differences[i] = calculate_weight(p[i], map_msg, scan);

        /* This way the smaller difference is greater */
        w[i] = 1 / (differences[i] + 1);

        /* Calculate the sum of all weights for normalization */
        sum_weights = sum_weights + w[i];
    }

    /* Normalize Weights */
    for (i = 0; i < N; i++) {
        value = w[i] / sum_weights;
        w[i] = value;
    }
}

void low_variance_resampling(float p[][3], float w[]) {
    float s;
    float resampled[N][3];
    float cumulative_sum[N];
    int i, m;
    float r, U;

    /* Calculate the cumulative sum of weights */
    s = 0;
    for (i = 0; i < N; i++) {
        s = s + w[i];
        cumulative_sum[i] = s;
    }
    cumulative_sum[N-1] = 1.0;

    /* Generate a random number for the start of the resampling */
    r = ((float) rand() / RAND_MAX) * (1 / (float) N);

    /* Loop for resampling */
    i = 0;
    for (m = 0; m < N; m++) {
        U = r + (float) m / (float) N;
        while (U > cumulative_sum[i]) {
            i = i + 1;
        }

        /* Add noise to the particle and add it to a new array */
        resampled[m][0] = p[i][0] + ((float)rand() / RAND_MAX) * (ERROR - (-ERROR)) + (-ERROR);
        resampled[m][1] = p[i][1] + ((float)rand() / RAND_MAX) * (ERROR - (-ERROR)) + (-ERROR);
        resampled[m][2] = p[i][2] + ((float)rand() / RAND_MAX) * (ERROR - (-ERROR)) + (-ERROR);
    }

    /* Make particles equal to resampled */
    for (i = 0; i < N; i++) {
        p[i][0] = resampled[i][0];
        p[i][1] = resampled[i][1];
        p[i][2] = resampled[i][2];
    }
}

int main(int argc, char* argv[]) {
    OccupancyGrid map_msg;
    ros::Publisher pub;
    int i;
    float particles[N][3];
    float weights[N];
    float prev_x, prev_y, prev_r;
    float dx, dy, dr;

    ros::init(argc, argv, "ParticleFilter");
    ros::NodeHandle nh;
    ros::Rate rate(1 / dt);
    
    // Create height map for the workspace. Dimension -> (8/resolution,15/resolution)
    map_msg = get_map();
    ERROR = map_msg.info.resolution;

    /* Creating a PoseArray publisher to visualize particles in RViz*/
    pub = nh.advertise<PoseArray>("/particle_filter", 10);

    /* Initialize Particles */
    initialize_particles(particles);
    publish_particles(particles, pub);

    /* Gather real pose of the robot for displacement later on */
    current_measurement(&prev_x, &prev_y, &prev_r);
    while (ros::ok()) {
        /* Calculate displacement after measurement */
        get_measurement(prev_x, prev_y, prev_r, &dx, &dy, &dr);
        prev_x = prev_x + dx;
        prev_y = prev_y + dy;
        prev_r = prev_r + dr;

        /* Update the particles based on the displacement */
        update_particles(particles, dx, dy, dr);

        /* Calculate the weight of each particle based on the difference between real laser scan and the particles */
        update_weights(particles, weights, map_msg);

        /* Resampling the particles to find the real localition */
        low_variance_resampling(particles, weights);

        /* Visualizing particles in RViz*/
        publish_particles(particles, pub);

        rate.sleep();
    }

    return 0;
}