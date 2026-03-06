#ifndef INITIALIZERS_H
#define INITIALIZERS_H

#include <ctime> // time()
#include <cmath> // for M_PI constant
#include <cstdlib> // srand(), rand()

/* ROS LIBRARIES */
#include <nav_msgs/OccupancyGrid.h>

#include "./utilities.h"

using namespace std;
using namespace nav_msgs;

float XBOUNDS = 40.0;
float _XBOUNDS = -20.0;
float YBOUNDS = 25.0;
float _YBOUNDS = -20.0;

OccupancyGrid initialize_map (float resolution, float width, float height, float origin_x, float origin_y, float value) {
    OccupancyGrid map;

    map = OccupancyGrid();
    map.header.frame_id = "odom";
    map.info.resolution = resolution;
    map.info.width = width;
    map.info.height = height;
    map.info.origin.position.x = origin_x;
    map.info.origin.position.y = origin_y;
    map.info.origin.position.z = 0.0;
    map.info.origin.orientation.x = 0.0;
    map.info.origin.orientation.y = 0.0;
    map.info.origin.orientation.z = 0.0;
    map.info.origin.orientation.w = 1.0;
    map.data.assign(height * width, 50);

    return map;
}

// void initialize_particles(float p[][3], float bounds) {
//     int i;

//     srand(time(NULL));
//     for (i = 0; i < N; i++) {
//         /* Initialize particles */
//         p[i][0] = ((float)rand() / RAND_MAX) * (bounds - (-bounds)) + (-bounds);
//         p[i][1] = ((float)rand() / RAND_MAX) * (bounds - (-bounds)) + (-bounds);
//         p[i][2] = ((float)rand() / RAND_MAX) * (M_PI - (-M_PI)) + (-M_PI);
//     }
// }
void initialize_particles(float p[][3]) {
    int i;

    srand(time(NULL));
    for (i = 0; i < N; i++) {
        /* Initialize particles */
        p[i][0] = ((float)rand() / RAND_MAX) * (XBOUNDS - (_XBOUNDS)) + (_XBOUNDS);
        p[i][1] = ((float)rand() / RAND_MAX) * (YBOUNDS - (_YBOUNDS)) + (_YBOUNDS);
        p[i][2] = ((float)rand() / RAND_MAX) * (M_PI - (-M_PI)) + (-M_PI);
    }
}
#endif