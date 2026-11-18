#!/bin/bash

# Layer 1: System Base
source /opt/ros/jazzy/setup.bash

# Helper function untuk source workspace di Documents/RoboticProject atau $HOME
source_ws() {
    local ws_name=$1
    if [ -f "$HOME/Documents/RoboticProject/$ws_name/install/setup.bash" ]; then
        source "$HOME/Documents/RoboticProject/$ws_name/install/setup.bash"
    elif [ -f "$HOME/$ws_name/install/setup.bash" ]; then
        source "$HOME/$ws_name/install/setup.bash"
    fi
}

# Layer 2: Vendor & Sensor Underlays
source_ws "leosim_ws"
source_ws "ws_sensors"
source_ws "ws_mycobot"

# Layer 3: Middle Overlays
source_ws "ws_slam"
source_ws "ws_navigation"
source_ws "ws_detection"
source_ws "ws_manipulator"

# Layer 4: Top Overlay (ws_main)
source_ws "ws_main"

echo "OK: All workspace layers sourced successfully!"
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$(ros2 pkg prefix mycobot_description)/share:$(ros2 pkg prefix leo_description)/share