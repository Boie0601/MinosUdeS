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

## Runtime linear-speed limit

In RViz's **Minos interface**, select or type a limit from 0.05 to 0.50 m/s and
click **Appliquer** or press Enter while the speed field is focused. The
displayed value is confirmed by the PLC communication node; this is not a
confirmation from the physical PLC or Nav2. The control is unavailable if the
communication node is offline. The limit applies to both
manual and autonomous linear commands, in either direction. When limiting a
moving command, angular velocity is scaled proportionally to preserve its
curvature. Existing acceleration ramping still applies, so reducing the limit
is not an emergency stop. Use the existing emergency-stop controls to stop.

Requests go to the state machine, which validates the range and approves the
limit. Decreases are allowed in every state; increases are refused during
emergency stop. The PLC communication node independently validates and enforces
the approved limit. As a backup against delayed approvals, it also ignores
increases after it receives the emergency state and immediately republishes its
current limit; the state machine can then reconcile its approved limit.
Refusals appear in RViz and the keyboard terminal.

The emergency state and approved limit travel on separate ROS topics: a limit
approved before an emergency may still arrive before the PLC node learns of the
emergency. This software guard cannot eliminate that communication window or
replace a physical emergency stop.

The PLC communication node starts at 0.50 m/s. If it restarts while the state
machine remains running, the state machine resends its approved limit, but the
PLC node can temporarily use 0.50 m/s before synchronization. A state-machine
restart synchronizes to the limit currently reported by the communication node.
After both restart, the default is 0.50 m/s; limits are not persisted. If the
state machine becomes unavailable, the PLC node retains its last limit and new
requests cannot be approved. A missing request confirmation is reported after
three seconds; it does not stop the robot. These ROS topics are not an access
control boundary: other ROS publishers could send approved limits unless the
ROS deployment restricts them.

The limit is an upper bound,
not a requested speed. Nav2, joystick (including turbo), and keyboard use a
0.50 m/s linear ceiling; the keyboard adjusts speed in 0.25 m/s steps. The PLC
node also publishes the selected limit to Nav2's
`/speed_limit` topic; do not run another publisher on this topic without
coordinating the limits. If changing Nav2's `FollowPath.desired_linear_vel`,
also update the shared hardware constants, RViz and joystick ceilings. Very low limits can
cause Nav2's progress checker to time out. This control is for the real-robot
PLC path, not Gazebo simulation.
Build and restart the updated packages once to install the feature; subsequent
limit changes do not require a rebuild or restart.

To change the same shared limit from the keyboard controller, run
`ros2 run minos_hardware key_controller` in a terminal and focus that terminal.
Press `-` to decrease it or `+` / `=` to increase it by 0.05 m/s. Wait for the
PLC confirmation in the terminal before making another change. Requests are
unavailable while PLC-node feedback is stale; a pending increase must be
confirmed before requesting another increase, but further decreases are
allowed. RViz and the keyboard controller both reflect
changes made by the other. Increasing the limit can immediately increase motion
if a higher speed is already commanded; use Space or the emergency stop to stop.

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
