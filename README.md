# Leo Rover + myCobot 280 Pi — Integration Branch Guide

This branch contains the integrated mission orchestration and operator web UI (`ws_main`) connected to `ws_detection`, `ws_navigation`, `ws_slam`, `ws_mycobot`, and `leosim_ws`.

---

## 1. Multi-Workspace Overlay / Underlay Architecture

This repository uses a **4-layer ROS 2 workspace chain** so sub-teams can develop independently without merge conflicts while sharing custom messages and actions (`leo_interfaces` and `object_detection_interfaces`):

```text
Layer 4 (Top Overlay)      : ws_main        ──▶ Integrator (mission_sequencer, mission_dashboard, combined URDF/TF)
Layer 3 (Middle Overlays)  : ws_slam        ──▶ RPLIDAR A2M12 driver & SLAM Toolbox
                             ws_navigation  ──▶ Nav2 stack & approach controller
                             ws_detection   ──▶ RealSense D435 driver, colour detector & object_detection_interfaces
                             ws_mycobot     ──▶ myCobot 280 Pi driver, MoveIt 2 & gripper control
Layer 2 (Base Overlay)     : leosim_ws      ──▶ Leo Rover base/simulation packages & leo_interfaces
Layer 1 (System Underlay)  : /opt/ros/jazzy ──▶ Core ROS 2 Jazzy distribution
```

**Why build & source order matters:**
* Each overlay depends on packages and custom interfaces compiled in the layers beneath it (`ws_main` imports `object_detection_interfaces` from `ws_detection` and `leo_interfaces` from `leosim_ws`).
* Workspaces must always be **built bottom-up** (Layer 1 → Layer 2 → Layer 3 → Layer 4) and **sourced in that exact sequence**.

---

## 2. Switch to `integration` and Pull Latest Changes

```bash
cd ~/Documents/RoboticProject/repo_tim
git fetch origin
git checkout integration
git pull origin integration
```

---

## 3. Environment Reset (`unset`) & Clean Build

Before building any workspace, you **must** clear existing ROS environment variables (`AMENT_PREFIX_PATH`, `CMAKE_PREFIX_PATH`, `COLCON_PREFIX_PATH`, `PYTHONPATH`, `LD_LIBRARY_PATH`). If old workspace paths remain active in your shell during `colcon build`, CMake will bake stale or circular overlay paths into `install/`, causing runtime `ModuleNotFoundError` failures.

### A. Full Clean Build (First-Time NUC Setup or After Interface Changes)

```bash
# 1. Reset all ROS environment variables and load the base system underlay
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash

# 2. Build Layer 2 (Base Overlay: leosim_ws)
cd ~/Documents/RoboticProject/repo_tim/leosim_ws
rm -rf build install log
colcon build --symlink-install
source install/setup.bash

# 3. Build Layer 3 (Middle Subsystem Overlays)
for ws in ws_slam ws_navigation ws_detection ws_mycobot; do
  cd ~/Documents/RoboticProject/repo_tim/$ws
  rm -rf build install log
  colcon build --symlink-install
  source install/setup.bash
done

# 4. Build Layer 4 (Top Integrator Overlay: ws_main)
cd ~/Documents/RoboticProject/repo_tim/ws_main
rm -rf build install log
colcon build --symlink-install
source install/setup.bash
```

### B. Quick Rebuild (`ws_main` Only)

If lower workspaces are already built and you only edited files inside `ws_main`:

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
source ~/Documents/RoboticProject/repo_tim/leosim_ws/install/setup.bash
source ~/Documents/RoboticProject/repo_tim/ws_slam/install/setup.bash
source ~/Documents/RoboticProject/repo_tim/ws_navigation/install/setup.bash
source ~/Documents/RoboticProject/repo_tim/ws_detection/install/setup.bash
source ~/Documents/RoboticProject/repo_tim/ws_mycobot/install/setup.bash

cd ~/Documents/RoboticProject/repo_tim/ws_main
rm -rf build install log
colcon build --symlink-install
```

---

## 4. Source All Workspace Layers (`source_all.sh`)

Run this in **every new terminal** from the repository root so `/opt/ros/jazzy` and all workspace overlays are chained cleanly:

```bash
cd ~/Documents/RoboticProject/repo_tim
source ws_main/source_all.sh
```

---

## 5. Run `mission_sequencer` and `mission_dashboard`

**Terminal 1 (Mission Sequencer):**

```bash
cd ~/Documents/RoboticProject/repo_tim
source ws_main/source_all.sh
ros2 run main_bringup mission_sequencer
```

*(Starts in `STANDBY` waiting for `START` on the UI. Use `--ros-args -p auto_start:=true` to run standalone without the UI.)*

**Terminal 2 (Web UI & E-Stop):**

```bash
cd ~/Documents/RoboticProject/repo_tim
source ws_main/source_all.sh
ros2 run main_bringup mission_dashboard
```

Open **`http://localhost:8080`** (or **`http://<NUC_IP>:8080`** from a remote laptop on the same network) in your browser:

* Click **START** to enable `/mission/enable`.
* Click **EMERGENCY STOP** or press **SPACEBAR** to trigger `/mission/estop` and immediately publish `0.0` velocity to `/cmd_vel`.

---

## 6. Key ROS 2 Interfaces

* `/detected_objects` (`object_detection_interfaces/msg/ObjectsDetectedStamped`)
* `/direct_object` (`leo_interfaces/action/DirectObject`)
* `/mission/enable` (`std_msgs/msg/Bool`)
* `/mission/estop` (`std_msgs/msg/Bool`)
* `/cmd_vel` (`geometry_msgs/msg/Twist`)