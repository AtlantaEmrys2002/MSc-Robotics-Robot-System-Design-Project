#!/bin/bash

echo "Building package..."

# Build object detection package

colcon build --packages-select object_detection object_detection_interfaces

# Source package

source install/setup.bash

# Run object detection
ros2 run object_detection colour

# REFERENCES

# Bash Scripts - https://www.w3schools.com/bash/bash_script.php
# UoM Documentation for Leo Rover - https://github.com/UoMMScRobotics/UOMDocumentationForLeoRover/tree/main

