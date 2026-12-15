#!/bin/bash

# ==============================================================================
# WORKSPACE OVERLAY CONFIGURATION
# Resolves paths dynamically so the repository works across different machines.
# ==============================================================================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

SEARCH_DIRS=(
    "$SCRIPT_DIR/.."                 # 1. Parent directory containing the workspaces
    "$PROJECT_ROOT"                  # 2. Main project directory
    "$PROJECT_ROOT/repo_tim"         # 3. Standard cloned team repository path
    "$HOME/Documents/RoboticProject" # 4. Local fallback path
    "$HOME"                          # 5. User home directory
)

# Layer 1: ROS 2 Jazzy system base
source /opt/ros/jazzy/setup.bash

# Extend the environment with the first matching workspace build found
source_ws() {
    local ws_name=$1
    for base_dir in "${SEARCH_DIRS[@]}"; do
        local setup_file="$base_dir/$ws_name/install/setup.bash"
        if [ -f "$setup_file" ]; then
            source "$setup_file" --extend
            echo "  [+] Loaded $ws_name -> $base_dir/$ws_name"
            return 0
        fi
    done
}

echo "Sourcing workspace layers..."

# Layer 2: Hardware & sensor underlays
source_ws "leosim_ws"
source_ws "ws_sensors"
source_ws "ws_mycobot"

# Layer 3: Subsystem overlays
source_ws "ws_slam"
source_ws "ws_navigation"
source_ws "ws_detection"
source_ws "ws_manipulator"

# Layer 4: Top integration layer
source_ws "ws_main"

# Gazebo Sim domain and 3D mesh resource paths
export ROS_DOMAIN_ID=0

MYCOBOT_SHARE=$(ros2 pkg prefix mycobot_description 2>/dev/null)/share
LEO_SHARE=$(ros2 pkg prefix leo_description 2>/dev/null)/share
[ -d "$MYCOBOT_SHARE" ] && export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$MYCOBOT_SHARE"
[ -d "$LEO_SHARE" ] && export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$LEO_SHARE"

echo "Ready: all workspace layers sourced (top layer: ws_main, ROS_DOMAIN_ID=$ROS_DOMAIN_ID)."