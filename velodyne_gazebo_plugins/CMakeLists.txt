cmake_minimum_required(VERSION 3.10)
project(velodyne_gazebo_plugins)

find_package(ament_cmake REQUIRED)

# Compatibility package: Gazebo Sim uses its native gpu_lidar sensor, so the
# former Gazebo Classic shared library is intentionally no longer built.
ament_package()
