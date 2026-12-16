

# Leo Rover + myCobot 280 Pi — Integration Branch Guide

This branch contains the integrated mission orchestration and operator web UI (`ws_main`) connected to `ws_detection`, `ws_navigation`, `ws_mycobot`, and `leosim_ws`.

## 1. Switch to `integration` and Pull Latest Changes
```bash
cd ~/Documents/RoboticProject/repo_tim
git fetch origin
git checkout integration
git pull origin integration
````

## 2. Clean Build (`ws_main`)

Reset old ROS environment variables first so no old workspace paths interfere:

  

Bash

```shell
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash

cd ~/Documents/RoboticProject/repo_tim/ws_main
rm -rf build install log
colcon build
```

## 3. Source All Workspace Layers

Run this in **every new terminal** from the repository root:

  

Bash

```shell
cd ~/Documents/RoboticProject/repo_tim
source ws_main/source_all.sh
```

## 4. Run `mission_sequencer` and `mission_dashboard`

Terminal 1 (Mission Sequencer):

  

Bash

```shell
cd ~/Documents/RoboticProject/repo_tim
source ws_main/source_all.sh
ros2 run main_bringup mission_sequencer
```

_(Starts in `STANDBY` waiting for `START` on the UI. Use `--ros-args -p auto_start:=true` to run standalone without the UI.)_

  

Terminal 2 (Web UI & E-Stop):

  

Bash

```shell
cd ~/Documents/RoboticProject/repo_tim
source ws_main/source_all.sh
ros2 run main_bringup mission_dashboard
```

Open **`http://localhost:8080`** in your browser:

  

- Click **START** to enable `/mission/enable`.
    
- Click **EMERGENCY STOP** or press **SPACEBAR** to trigger `/mission/estop` and publish `0.0` velocity to `/cmd_vel`.
    

## 5. Key ROS 2 Interfaces

- `/detected_objects` (`object_detection_interfaces/msg/ObjectsDetectedStamped`)
    
- `/direct_object` (`leo_interfaces/action/DirectObject`)
    
- `/mission/enable` (`std_msgs/msg/Bool`)
    
- `/mission/estop` (`std_msgs/msg/Bool`)
    
- `/cmd_vel` (`geometry_msgs/msg/Twist`)