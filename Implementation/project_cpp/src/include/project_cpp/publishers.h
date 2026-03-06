#ifndef PUBLISHERS_H
#define PUBLISHERS_H

#include <ros/ros.h>
#include <geometry_msgs/PoseArray.h>
#include "./utilities.h"

using namespace std;
using namespace geometry_msgs;

void publish_particles(float p[][3], ros::Publisher pub) {
    int i;
    PoseArray posearray;

    /* Create an instance of PoseArray*/
    posearray = PoseArray();
    posearray.header.stamp = ros::Time::now();
    posearray.header.frame_id = "map";
    posearray.poses.resize(N);

    /* Add each particle to the message */
    for (i = 0; i < N; i++) {
        /* Position */
        posearray.poses[i].position.x = p[i][0];
        posearray.poses[i].position.y = p[i][1];

        /* Orientation */
        posearray.poses[i].orientation = quaternion_from_euler(0.0, 0.0, p[i][2]);
    }

    pub.publish(posearray);
}

#endif