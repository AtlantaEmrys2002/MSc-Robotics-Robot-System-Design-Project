# Maps

No pre-built map is loaded during the mission (RQ4.1): every run, slam_toolbox builds the map from scratch.

This folder only stores maps saved while debugging, so that runs can be reviewed:

```bash
ros2 run nav2_map_server map_saver_cli -f maps/<date>_<scene>
```

Commit the YAML and the image together, and note the place, date, matching Git commit and parameter version. These maps are never loaded during the mission.
