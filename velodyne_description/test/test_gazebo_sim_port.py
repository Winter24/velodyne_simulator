from pathlib import Path
import xml.etree.ElementTree as ET
import yaml


ROOT = Path(__file__).resolve().parents[2]


def test_no_gazebo_classic_build_or_plugin_dependencies():
    files = [
        ROOT / "velodyne_description" / "CMakeLists.txt",
        ROOT / "velodyne_description" / "package.xml",
        ROOT / "velodyne_gazebo_plugins" / "CMakeLists.txt",
        ROOT / "velodyne_gazebo_plugins" / "package.xml",
        ROOT / "velodyne_simulator" / "package.xml",
    ]
    combined = "\n".join(path.read_text() for path in files)
    forbidden = (
        "find_package(gazebo",
        "gazebo_ros_pkgs",
        "gazebo_dev",
        "libgazebo_ros_velodyne_laser.so",
    )
    assert not [token for token in forbidden if token in combined]


def test_description_declares_gazebo_sim_runtime():
    manifest = (ROOT / "velodyne_description" / "package.xml").read_text()
    for package in ("ros_gz_sim", "ros_gz_bridge", "robot_state_publisher", "xacro"):
        assert f"<exec_depend>{package}</exec_depend>" in manifest


SENSORS = {
    "VLP-16.urdf.xacro": ("${lasers}", "-${15.0*M_PI/180.0}", "${15.0*M_PI/180.0}"),
    "HDL-32E.urdf.xacro": ("${lasers}", "-${30.67*M_PI/180.0}", "${10.67*M_PI/180.0}"),
    "VLP-32C.urdf.xacro": ("${lasers}", "${-25.0*M_PI/180.0}", "${15.0*M_PI/180.0}"),
}


def test_all_macros_use_native_gpu_lidar_contract():
    for filename, (samples, min_angle, max_angle) in SENSORS.items():
        path = ROOT / "velodyne_description" / "urdf" / filename
        root = ET.parse(path).getroot()
        sensors = root.findall(".//sensor")
        assert len(sensors) == 1, filename
        sensor = sensors[0]
        assert sensor.attrib["type"] == "gpu_lidar"
        assert sensor.findtext("topic") == "${topic}"
        assert sensor.findtext("gz_frame_id") == "${name}"
        assert sensor.findtext("lidar/scan/vertical/samples") == samples
        assert sensor.findtext("lidar/scan/vertical/min_angle") == min_angle
        assert sensor.findtext("lidar/scan/vertical/max_angle") == max_angle
        assert sensor.findtext("lidar/noise/stddev") == "${noise}"


def test_example_invokes_all_xacro_sensor_macros():
    example = (ROOT / "velodyne_description" / "urdf" / "example.urdf.xacro").read_text()
    for macro in ("VLP-16", "HDL-32E", "VLP-32C"):
        assert f"<xacro:{macro} " in example


def test_world_loads_required_gazebo_sim_systems():
    world_path = ROOT / "velodyne_description" / "world" / "example.sdf"
    root = ET.parse(world_path).getroot()
    assert root.attrib["version"] == "1.12"
    plugins = {plugin.attrib["filename"] for plugin in root.findall(".//plugin")}
    assert {
        "gz-sim-physics-system",
        "gz-sim-user-commands-system",
        "gz-sim-scene-broadcaster-system",
        "gz-sim-sensors-system",
    } <= plugins


def test_bridge_maps_all_point_cloud_topics_to_ros():
    bridge_path = ROOT / "velodyne_description" / "config" / "bridge.yaml"
    entries = yaml.safe_load(bridge_path.read_text())
    assert {entry["ros_topic_name"]: entry["gz_topic_name"] for entry in entries} == {
        "/velodyne_points": "/velodyne_points/points",
        "/velodyne_points2": "/velodyne_points2/points",
        "/velodyne_points3": "/velodyne_points3/points",
    }
    for entry in entries:
        assert entry["ros_type_name"] == "sensor_msgs/msg/PointCloud2"
        assert entry["gz_type_name"] == "gz.msgs.PointCloudPacked"
        assert entry["direction"] == "GZ_TO_ROS"


def test_launch_uses_ros_gz_graph_only():
    launch_file = ROOT / "velodyne_description" / "launch" / "example-launch.py"
    source = launch_file.read_text()
    for required in ("ros_gz_sim", "ros_gz_bridge", "robot_state_publisher", "rviz2"):
        assert required in source
    assert "GZ_SIM_RESOURCE_PATH" in source
    for forbidden in (
        "gazebo_msgs/SpawnEntity",
        "libgazebo_ros_factory.so",
        "GAZEBO_MODEL_PATH",
        "cmd=['gazebo'",
    ):
        assert forbidden not in source
