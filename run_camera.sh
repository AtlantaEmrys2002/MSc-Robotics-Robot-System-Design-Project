#!/bin/bash

# Run camera (with point cloud) and start topic /camera

ros2 launch realsense2_camera rs_launch.py depth_module.profile:=1280x720x30 pointcloud.enable:=true align_depth.enable:=true


# REFERENCES

# UoM Leo Rover Documentation - https://github.com/UoMMScRobotics/UOMDocumentationForLeoRover/blob/main/Task06_Using_Sensors/RealSenseCamera.md
