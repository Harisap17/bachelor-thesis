#ifndef UTILITIES_H
#define UTILITIES_H

#define N 4000  // Number of particles for the particle filter
#define dt 0.01 // Time between measurements

#include <gazebo_msgs/ModelStates.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

using namespace std;
using namespace gazebo_msgs;

string gazebo_name = "/";

geometry_msgs::Quaternion quaternion_from_euler(double roll, double pitch, double yaw) {
    tf2::Quaternion tf2_quaternion;
    geometry_msgs::Quaternion quaternion;

    // Calculating yaw from tf2
    tf2_quaternion.setRPY(roll, pitch, yaw);

    // Casting tf2/LinearMath/Quaternion to geometry_msgs/Quaternion
    quaternion.x = tf2_quaternion.x();
    quaternion.y = tf2_quaternion.y();
    quaternion.z = tf2_quaternion.z();
    quaternion.w = tf2_quaternion.w();

    return quaternion;
}


/* Given an odom mesg it returns the yaw of the robot */
float get_rotation (geometry_msgs::Quaternion quaternion) {
    double roll, pitch, yaw;
    tf2::Quaternion tf2_quaternion;

    // Casting geometry_msgs to tf2
    tf2_quaternion.setX(quaternion.x);
    tf2_quaternion.setY(quaternion.y);
    tf2_quaternion.setZ(quaternion.z);
    tf2_quaternion.setW(quaternion.w);

    // Calculating angle
    tf2::Matrix3x3(tf2_quaternion).getRPY(roll, pitch, yaw);

    return yaw;
}

int get_index (ModelStates msg) {
    int i, length;

    length = msg.name.size();
    for (i = 0; i < length; i++) {
        if (strcmp(msg.name[i].c_str(), gazebo_name.c_str()) == 0) {
            return i;
        }
    }

    return -1;
}

void current_measurement (float *x, float *y, float *yaw) {
    int index;
    ModelStates msg;

    msg = *(ros::topic::waitForMessage<ModelStates>("/gazebo/model_states", ros::Duration(100)));
    index = get_index(msg);
    *x = msg.pose[index].position.x;
    *y = msg.pose[index].position.y;
    *yaw = get_rotation(msg.pose[index].orientation);
}

void get_measurement (float prev_x, float prev_y, float prev_r, float *dx, float *dy, float *dr) {
    float x, y, yaw;

    current_measurement(&x, &y, &yaw);
    *dx = x - prev_x;
    *dy = y - prev_y;
    *dr = yaw - prev_r;
}

float angle_normalization (float radians) {
    if (radians > M_PI) {
        radians = radians - (2 * M_PI);
    } else if (radians < -M_PI) {
        radians = radians + (2 * M_PI);
    }

    return radians;
}

int pose_to_cell (float axis, float offset, float cell_size) {
    return (int) ((axis - offset) / cell_size);
}

float euclidean_distance (float dx, float dy) {
    float sum;

    sum = (dx * dx) + (dy * dy);
    return sqrt(sum);
}

#endif