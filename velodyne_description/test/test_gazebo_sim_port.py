from pathlib import Path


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
