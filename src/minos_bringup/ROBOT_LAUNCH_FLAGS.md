# `robot.launch.py` flags

```bash
ros2 launch minos_bringup robot.launch.py [flag:=value ...]
```

| Flag | Default | What it does |
|---|---|---|
| **Sensors / hardware** | | |
| `lidar` | `true` | Starts the RPLIDAR A2M12 (publishes `/scan`). |
| `camera` | `true` | Starts the RealSense D415 (color + aligned depth, synced, publishes `/camera/camera/...`). |
| `imu` | `true` | Starts the TM151 IMU (publishes `/imu/data`). |
| `hardware` | `true` | Starts the PLC communication (`plc_com`), the `state_machine`, and `motor_to_odom` (wheel odometry on `/odom`). |
| **Driving** | | |
| `teleop` | `false` | Starts joystick teleop (publishes `/cmd_vel_teleop`). |
| `twist_mux` | `true` | Merges `/cmd_vel_teleop` and `/cmd_vel_nav_safe` into `/cmd_vel` for the PLC. |
| `navigation` | `false` | Starts Nav2. Enable it only after checking the sensors and TF. |
| **RTAB-Map** | | |
| `rtabmap` | `true` | Starts RTAB-Map (`rtabmap_cam.launch.py`), which publishes `map -> odom` and `/map`. |
| `localization` | `false` | `false` = mapping (adds to the database). `true` = loads the saved map and localizes in it without changing it. |
| `localization_tags_only` | `false` | Only works with `localization:=true`. Relocalizes from AprilTags only (no camera image matching, no lidar proximity, tag orientation used). Ignored when mapping. The map must contain tags. |
| `grid_from_depth` | `false` | Occupancy grid source: `false` = lidar only (like main), `true` = lidar + camera depth (also sees tables, shelves, overhangs). |
| `database_path` | `~/Minos/src/minos_navigation/maps/minos_real.db` | The RTAB-Map database file to save to or load from (the sim uses a different file). |
| `initial_pose` | `''` | Localization only. Starting pose in the map: `"x y z roll pitch yaw"`. Empty = RTAB-Map's default. |
| **Visualization** | | |
| `rtabmap_viz` | `false` | Opens the RTAB-Map window (graph, loop closures, tags). |
| `rviz` | `false` | Opens RViz with the Minos config, plus a voxel cloud of the camera. |

Always started (no flag): the robot model / fixed TFs (`minos_description`) and the
EKF (`minos_localization`, publishes `/odometry/filtered` and `odom -> base_footprint`).

## Examples

```bash
# Map (lidar grid, camera + tags for loop closure) ET DELETE LA MAP
ros2 launch minos_bringup robot.launch.py rtabmap_viz:=true rtabmap_args:=--delete_db_on_start

# Map (lidar grid, camera + tags for loop closure)
ros2 launch minos_bringup robot.launch.py

# Localize with AprilTags only, with Nav2
ros2 launch minos_bringup robot.launch.py localization:=true localization_tags_only:=true navigation:=true

# Map with lidar + depth grid and the RTAB-Map window
ros2 launch minos_bringup robot.launch.py grid_from_depth:=true rtabmap_viz:=true
```

## Notes

- Tags are optional when mapping: without them, mapping and `localization:=true` work
  normally, but `localization_tags_only:=true` has nothing to localize from.
- AprilTag family 36h11, tag ID 0 is ignored (RTAB-Map needs IDs > 0). Tag size is set by
  `Marker/Length` and `Marker/Lengths` in `minos_rtabmap/config/rtabmap.yaml` (keep both equal).
- Re-map after changing the tag size or adding tags.
