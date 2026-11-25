#!/bin/bash

# ==============================================================================
# MAIN CONFIGURATION (Edit/add paths here if folder structure differs)
# Topmost entry = HIGHEST PRIORITY
# ==============================================================================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

SEARCH_DIRS=(
    "$SCRIPT_DIR/.."                 # 1. Parent directory where this script is executed
    "$PROJECT_ROOT"                  # 2. Main project directory (e.g., RoboticProject)
    "$PROJECT_ROOT/repo_tim"         # 3. Cloned/pulled team GitHub repository directory
    "$HOME/Documents/RoboticProject" # 4. Standard fallback path
    "$HOME"                          # 5. User home directory
)

# Layer 1: System Base ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash

# Helper function: automatically searches for workspaces across SEARCH_DIRS (first match wins)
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

echo "Sourcing workspaces..."

# Layer 2: Vendor & Sensor Underlays
source_ws "leosim_ws"
source_ws "ws_sensors"
source_ws "ws_mycobot"

# Layer 3: Middle Overlays (Navigation, Perception, Manipulator teams)
source_ws "ws_slam"
source_ws "ws_navigation"
source_ws "navigation_and_tasks"
source_ws "ws_detection"
source_ws "ws_manipulator"

# Layer 4: Top Overlay (ws_main - automatically uses ws_main from the highest-priority path)
source_ws "ws_main"

# Network & Gazebo Sim Configuration
export ROS_DOMAIN_ID=0

MYCOBOT_SHARE=$(ros2 pkg prefix mycobot_description 2>/dev/null)/share
LEO_SHARE=$(ros2 pkg prefix leo_description 2>/dev/null)/share
[ -d "$MYCOBOT_SHARE" ] && export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$MYCOBOT_SHARE"
[ -d "$LEO_SHARE" ] && export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$LEO_SHARE"

echo "OK: All workspace layers sourced successfully!"