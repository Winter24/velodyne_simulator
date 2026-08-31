from pathlib import Path
import xml.etree.ElementTree as ET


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
