# Velodyne Gazebo Sim Jetty Port Design

## Goal

Port the `velodyne_simulator` repository from Gazebo Classic to Gazebo Sim
Jetty on ROS 2 Lyrical. The resulting packages must build without Gazebo
Classic and publish simulated Velodyne point clouds to the existing ROS topic
names.

## Supported platform

- Ubuntu 26.04 (Resolute)
- ROS 2 Lyrical
- Gazebo Jetty
- `ros_gz` from the ROS 2 Lyrical package repository

Gazebo Classic compatibility is explicitly out of scope.

## Architecture

Gazebo Sim's native GPU lidar sensor will produce simulated scan data. A
`ros_gz_bridge` parameter bridge will translate Gazebo Transport point-cloud
messages to `sensor_msgs/msg/PointCloud2`. This replaces the custom Gazebo
Classic shared library and avoids embedding ROS APIs inside a simulator plugin.

The data path is:

1. A Velodyne Xacro macro defines links, meshes, joints, and a Gazebo Sim GPU
   lidar sensor.
2. Gazebo Sim loads the robot and sensor into the selected world.
3. The sensor publishes its point cloud over Gazebo Transport.
4. `ros_gz_bridge` republishes the cloud on the macro's existing ROS topic.
5. Existing ROS consumers subscribe to `sensor_msgs/msg/PointCloud2` without
   changing their topic names.

## Package changes

### `velodyne_description`

- Raise the minimum CMake version to 3.10.
- Remove configure-time and manifest dependencies on `gazebo` and
  `gazebo_ros_pkgs`.
- Add runtime dependencies required by the new launch path: `ros_gz_sim`,
  `ros_gz_bridge`, `robot_state_publisher`, and `xacro`.
- Preserve installation of meshes, URDF/Xacro files, worlds, models, RViz
  configuration, and launch files.
- Replace Gazebo Classic launch commands and `/spawn_entity` service calls with
  supported `ros_gz_sim` launch and spawn actions.
- Configure Gazebo resource paths through the Gazebo Sim mechanism rather than
  `GAZEBO_MODEL_PATH` and the Classic package export tag.

### Velodyne sensor macros

- Preserve public macro names and existing parameters for VLP-16, VLP-32C,
  and HDL-32E wherever Gazebo Sim has an equivalent setting.
- Preserve link and frame names, mesh geometry, update rate, horizontal and
  vertical sampling, angular limits, range limits, and Gaussian noise.
- Replace `libgazebo_ros_velodyne_laser.so` blocks with Gazebo Sim GPU lidar
  sensor definitions.
- Derive deterministic Gazebo Transport topic names from the existing `topic`
  macro parameter so each sensor can be bridged independently.
- Document any unavoidable difference between the Classic ray model and the
  Jetty GPU lidar output.

### `velodyne_gazebo_plugins`

- Remove the Gazebo Classic C++ target and its dependencies.
- Retain a lightweight compatibility package only if another package in this
  workspace still declares it as a dependency; otherwise remove it from the
  metapackage dependency graph.
- Do not introduce a replacement custom C++ plugin unless testing proves the
  native sensor cannot satisfy the required PointCloud2 behavior.

### `velodyne_simulator`

- Update metapackage dependencies so it refers only to packages that build and
  run on ROS 2 Lyrical and Gazebo Jetty.

## Launch behavior

The example launch file will:

1. Process the example Xacro into a robot description.
2. Start Gazebo Sim with the example world.
3. Spawn the robot through `ros_gz_sim`.
4. Start `robot_state_publisher`.
5. Start one or more `ros_gz_bridge` bridges for the configured lidar topics.
6. Optionally start RViz using the existing configuration.

Launch failures must identify missing `ros_gz` packages or missing resources
through normal ROS launch errors rather than silently falling back to Gazebo
Classic.

## Compatibility

The ROS-facing contract remains:

- Message type: `sensor_msgs/msg/PointCloud2`
- Existing topic parameter values, including `/velodyne_points`
- Existing sensor link and frame names
- Existing public Xacro macro names

Gazebo Transport topic names and simulator-internal sensor types may change
because they are not part of the existing ROS-facing contract.

## Verification

Automated checks will cover:

- No source manifest or CMake file requires Gazebo Classic packages.
- Xacro expansion succeeds for the example robot and all three sensor macros.
- The repository builds under a clean ROS 2 Lyrical environment.
- The full workspace builds without skipping the Velodyne packages.
- The example launch starts Gazebo Sim and spawns the robot.
- At least one message is received on `/velodyne_points` as
  `sensor_msgs/msg/PointCloud2` with the expected frame.

Runtime verification will use bounded timeouts so failures cannot leave Gazebo
or bridge processes running indefinitely.

## Migration constraints

- Do not install or source ROS 2 Humble in the Lyrical build environment.
- Do not install Gazebo Classic from unsupported repositories.
- Do not merely rename CMake dependencies: Gazebo Classic and Gazebo Sim plugin
  APIs are not interchangeable.
- Keep unrelated workspace packages and user changes untouched.
