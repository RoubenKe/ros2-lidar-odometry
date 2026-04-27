# ROS2 LiDAR Odometry

This Projects implements an ICP based lidar odometry node in ROS2.

# Overview

It implements a ROS2 C++ node that subscribes to LiDAR point cloud data and estimates odometry using an ICP-based SLAM approach.

The node is designed to work with `sensor_msgs/msg/PointCloud2` messages (e.g. from an Ouster LiDAR).


## Setup
'''bash
colcon build
source install/setup.bash

## Run
ros2 run st190649 lidar_odometry
