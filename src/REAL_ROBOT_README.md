# Minos real-robot bringup

The repository is now split so real hardware is the safe default (`use_sim_time:=false`).

## Expected ROS interfaces from existing hardware/drivers
- `/odom` (`nav_msgs/Odometry`) from the PLC/odometry interface
- `/imu/data` (`sensor_msgs/Imu`)
- `/scan` (`sensor_msgs/LaserScan`)
- camera topics configured for RTAB-Map when used
- `/cmd_vel` is the final velocity command consumed by the existing PLC interface

## First physical test
```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch minos_bringup robot.launch.py
```
This intentionally starts with `navigation:=false` and `rtabmap:=false`.

Validate `/odom`, `/imu/data`, `/scan`, TF, and manual teleop first. Then:
```bash
ros2 launch minos_bringup robot.launch.py navigation:=true
```
RTAB-Map can be enabled separately with `rtabmap:=true` after its real D455 topic arguments are verified.

## Simulation smoke test
```bash
ros2 launch minos_bringup sim.launch.py world:=office
```

## Important
The EKF still consumes `/odom`, matching the current project interface. Do not run another node that also publishes the same `odom -> base_footprint` TF. Confirm the PLC odometry node's TF behavior before enabling EKF on the floor.


## Full simulation bringup

The default simulation now launches Gazebo, robot_state_publisher, the Gazebo/ROS bridge, EKF, teleop/twist_mux, RTAB-Map, Nav2 and RViz:

```bash
ros2 launch minos_bringup sim.launch.py world:=office
```

Useful switches:

```bash
# Gazebo/infrastructure only
ros2 launch minos_bringup sim.launch.py world:=office navigation:=false rtabmap:=false rviz:=false

# Disable joystick/teleop
ros2 launch minos_bringup sim.launch.py world:=office teleop:=false

# Show RTAB-Map's own GUI in addition to RViz
ros2 launch minos_bringup sim.launch.py world:=office rtabmap_viz:=true
```

Simulation exposes the same downstream sensor names intended for the real robot: `/imu/data`, `/scan`, camera topics, and EKF output `/odometry/filtered`. Gazebo's internal IMU topic `/demo/imu` is renamed by the bridge to ROS `/imu/data`.
