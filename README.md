# Velodyne Simulator

Velodyne VLP-16, VLP-32C and HDL-32E descriptions for ROS 2 Lyrical and
Gazebo Sim Jetty. The simulator uses Gazebo's native GPU lidar and
`ros_gz_bridge`; Gazebo Classic is not supported.

## Requirements

- Ubuntu 26.04
- ROS 2 Lyrical
- Gazebo Sim Jetty

```bash
sudo apt update
sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro
```

## Build

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to velodyne_simulator
source install/setup.bash
```

Do not source ROS 2 Humble and Lyrical in the same shell.

## Run

```bash
ros2 launch velodyne_description example-launch.py
```

For a server-only simulation:

```bash
ros2 launch velodyne_description example-launch.py rviz:=false headless:=true
```

The example publishes:

- `/velodyne_points` with frame `velodyne`
- `/velodyne_points2` with frame `velodyne2`
- `/velodyne_points3` with frame `velodyne3`

All three topics use `sensor_msgs/msg/PointCloud2` and include the fields
`x`, `y`, `z`, `intensity`, and `ring`.

## Xacro API

The public macros remain `VLP-16`, `VLP-32C`, and `HDL-32E`. Existing
parameters such as `parent`, `name`, `topic`, `hz`, `lasers`,
`samples`, ranges, noise, and horizontal angles remain available. The
legacy `gpu` parameter is accepted for compatibility but Gazebo Jetty always
uses `gpu_lidar`.

Gazebo Sim's native GPU lidar supports uniformly distributed vertical rays.
Consequently, VLP-32C uses 32 uniform samples from -25 to +15 degrees instead
of the nonuniform firing table used by the former custom Classic plugin.
