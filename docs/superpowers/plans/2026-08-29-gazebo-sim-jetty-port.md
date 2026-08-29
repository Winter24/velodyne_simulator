# Gazebo Sim Jetty Velodyne Port Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make all `velodyne_simulator` packages build and run on ROS 2 Lyrical with Gazebo Sim Jetty while preserving the existing ROS PointCloud2 topics and sensor frames.

**Architecture:** Replace the Gazebo Classic ROS plugin with Gazebo Sim's native `gpu_lidar` sensor. Publish point clouds on deterministic Gazebo Transport topics and bridge them to ROS with `ros_gz_bridge`; keep the description package responsible for models and launch behavior and reduce the old plugin package to a compatibility package with no Classic code.

**Tech Stack:** ROS 2 Lyrical, ament_cmake, Xacro/URDF, SDFormat 1.12, Gazebo Sim Jetty (gz-sim 10), ros_gz_sim, ros_gz_bridge, launch_ros, pytest.

## Global Constraints

- Supported platform is Ubuntu 26.04 (Resolute), ROS 2 Lyrical, Gazebo Jetty, and `ros_gz` from the Lyrical repository.
- Gazebo Classic compatibility is out of scope.
- Preserve `sensor_msgs/msg/PointCloud2`, existing ROS topic parameter values, existing sensor link/frame names, and public Xacro macro names.
- Do not source ROS 2 Humble, install Gazebo Classic, or modify unrelated workspace packages.
- The VLP-32C native sensor uses 32 uniformly distributed vertical samples because Gazebo Sim's native GPU lidar has no per-ray nonuniform vertical-angle list.

---

## File map

- `velodyne_description/CMakeLists.txt`: install resources and register package tests; no simulator configure dependency.
- `velodyne_description/package.xml`: declare only Lyrical / Gazebo Sim dependencies.
- `velodyne_description/urdf/*.urdf.xacro`: retain public macros and define native Gazebo Sim GPU lidar sensors.
- `velodyne_description/urdf/example.urdf.xacro`: instantiate the three sensor models and retain public example arguments.
- `velodyne_description/launch/example-launch.py`: own simulator, spawn, bridge, robot-state, and optional RViz lifecycle.
- `velodyne_description/world/example.sdf`: minimal Jetty world with required systems and visible scan targets.
- `velodyne_description/config/bridge.yaml`: PointCloudPacked-to-PointCloud2 bridge contract.
- `velodyne_description/test/test_gazebo_sim_port.py`: static manifest, launch, and sensor regression tests.
- `velodyne_gazebo_plugins/CMakeLists.txt`, `velodyne_gazebo_plugins/package.xml`: compatibility package with no Classic target.
- `velodyne_simulator/package.xml`: metapackage dependency graph.
- `README.md`: platform, migration limitation, launch and topic instructions.

### Task 1: Remove Gazebo Classic build dependencies

**Files:**
- Modify: `velodyne_description/CMakeLists.txt`
- Modify: `velodyne_description/package.xml`
- Modify: `velodyne_gazebo_plugins/CMakeLists.txt`
- Modify: `velodyne_gazebo_plugins/package.xml`
- Modify: `velodyne_simulator/package.xml`
- Create: `velodyne_description/test/test_gazebo_sim_port.py`

**Interfaces:**
- Consumes: ROS 2 Lyrical package names installed under `/opt/ros/lyrical`.
- Produces: buildable `velodyne_description`, `velodyne_gazebo_plugins`, and `velodyne_simulator` packages with no Classic package lookup.

- [ ] **Step 1: Write the failing dependency regression test**

Create `velodyne_description/test/test_gazebo_sim_port.py` with a test that reads the repository files and rejects `find_package(gazebo...)`, `gazebo_ros_pkgs`, `gazebo_dev`, `gazebo_ros`, and `libgazebo_ros_velodyne_laser.so`. It must also assert that `velodyne_description/package.xml` declares `ros_gz_sim` and `ros_gz_bridge`.

```python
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
```

- [ ] **Step 2: Run the test and verify RED**

Run: `python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py`

Expected: both tests fail because Classic tokens are present and `ros_gz_*` dependencies are absent.

- [ ] **Step 3: Implement minimal manifest and CMake migration**

Set every package's `cmake_minimum_required` to `3.10`, remove all Classic `find_package`, target, include, link, and export statements, and keep `velodyne_gazebo_plugins` as an empty ament compatibility package. Declare these runtime dependencies in `velodyne_description/package.xml`:

```xml
<exec_depend>launch</exec_depend>
<exec_depend>launch_ros</exec_depend>
<exec_depend>robot_state_publisher</exec_depend>
<exec_depend>ros_gz_bridge</exec_depend>
<exec_depend>ros_gz_sim</exec_depend>
<exec_depend>rviz2</exec_depend>
<exec_depend>urdf</exec_depend>
<exec_depend>xacro</exec_depend>
<test_depend>ament_cmake_pytest</test_depend>
```

Retain `velodyne_gazebo_plugins` in the metapackage for downstream manifest compatibility, but make its manifest depend only on `ament_cmake`.
Register the regression file in `velodyne_description/CMakeLists.txt`:

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(gazebo_sim_port test/test_gazebo_sim_port.py)
endif()
```

- [ ] **Step 4: Verify GREEN and isolated builds**

Run:

```bash
python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py
cd /home/winter24/ros2_ws
env -i HOME="$HOME" USER="$USER" PATH=/opt/ros/lyrical/bin:/usr/local/bin:/usr/bin:/bin bash --noprofile --norc -c '
  source /opt/ros/lyrical/setup.bash
  colcon build --packages-select velodyne_description velodyne_gazebo_plugins velodyne_simulator
'
```

Expected: pytest passes and all three packages finish.

- [ ] **Step 5: Commit**

```bash
git add velodyne_description velodyne_gazebo_plugins velodyne_simulator
git commit -m "build: remove Gazebo Classic dependencies"
```

### Task 2: Convert all sensor macros to native GPU lidar

**Files:**
- Modify: `velodyne_description/urdf/VLP-16.urdf.xacro`
- Modify: `velodyne_description/urdf/VLP-32C.urdf.xacro`
- Modify: `velodyne_description/urdf/HDL-32E.urdf.xacro`
- Modify: `velodyne_description/test/test_gazebo_sim_port.py`

**Interfaces:**
- Consumes: existing macro parameters `origin`, `parent`, `name`, `topic`, `hz`, `lasers`, `samples`, `collision_range`, `min_range`, `max_range`, `noise`, `min_angle`, `max_angle`, and `gpu`.
- Produces: one Gazebo Sim `gpu_lidar` sensor per macro; `${topic}` is the Gazebo Transport point-cloud topic and `${name}` remains the frame/link name.

- [ ] **Step 1: Add failing sensor-contract tests**

Extend `test_gazebo_sim_port.py`:

```python
import xml.etree.ElementTree as ET


SENSORS = {
    "VLP-16.urdf.xacro": ("${lasers}", "-${15.0*M_PI/180.0}", "${15.0*M_PI/180.0}"),
    "HDL-32E.urdf.xacro": ("${lasers}", "-${30.67*M_PI/180.0}", "${10.67*M_PI/180.0}"),
    "VLP-32C.urdf.xacro": ("${lasers}", "${-25.0*M_PI/180.0}", "${15.0*M_PI/180.0}"),
}


def test_all_macros_use_native_gpu_lidar_contract():
    for filename, (samples, min_angle, max_angle) in SENSORS.items():
        path = ROOT / "velodyne_description" / "urdf" / filename
        root = ET.parse(path).getroot()
        sensor = root.find(".//sensor")
        assert sensor is not None
        assert sensor.attrib["type"] == "gpu_lidar"
        assert sensor.findtext("topic") == "${topic}"
        assert sensor.findtext("gz_frame_id") == "${name}"
        assert sensor.findtext("lidar/scan/vertical/samples") == samples
        assert sensor.findtext("lidar/scan/vertical/min_angle") == min_angle
        assert sensor.findtext("lidar/scan/vertical/max_angle") == max_angle
        assert sensor.findtext("lidar/noise/stddev") == "${noise}"
```

- [ ] **Step 2: Run the sensor test and verify RED**

Run: `python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py -k native_gpu`

Expected: failure showing current sensor type `gpu_ray` or `ray` and missing `topic` / `gz_frame_id`.

- [ ] **Step 3: Replace each Classic sensor block**

Keep each file's mechanical links and public macro signature. Replace the conditional `gpu_ray` / `ray` blocks and ROS plugin with this native pattern, substituting only that model's vertical limits and sample expression from `SENSORS`:

```xml
<gazebo reference="${name}">
  <sensor type="gpu_lidar" name="${name}_lidar">
    <pose>0 0 0 0 0 0</pose>
    <topic>${topic}</topic>
    <gz_frame_id>${name}</gz_frame_id>
    <always_on>true</always_on>
    <visualize>false</visualize>
    <update_rate>${hz}</update_rate>
    <lidar>
      <scan>
        <horizontal>
          <samples>${samples}</samples>
          <resolution>1</resolution>
          <min_angle>${min_angle}</min_angle>
          <max_angle>${max_angle}</max_angle>
        </horizontal>
        <vertical>
          <samples>${lasers}</samples>
          <resolution>1</resolution>
          <min_angle>-${15.0*M_PI/180.0}</min_angle>
          <max_angle>${15.0*M_PI/180.0}</max_angle>
        </vertical>
      </scan>
      <range>
        <min>${min_range}</min>
        <max>${max_range}</max>
        <resolution>0.001</resolution>
      </range>
      <noise>
        <type>gaussian</type>
        <mean>0.0</mean>
        <stddev>${noise}</stddev>
      </noise>
    </lidar>
  </sensor>
</gazebo>
```

The block above is complete for VLP-16. For the other two files, use the same
block and replace only the two vertical-angle contents with these exact
expressions:

| File | `min_angle` content | `max_angle` content |
|---|---|---|
| `VLP-16.urdf.xacro` | `-${15.0*M_PI/180.0}` | `${15.0*M_PI/180.0}` |
| `HDL-32E.urdf.xacro` | `-${30.67*M_PI/180.0}` | `${10.67*M_PI/180.0}` |
| `VLP-32C.urdf.xacro` | `${-25.0*M_PI/180.0}` | `${15.0*M_PI/180.0}` |

Keep `gpu` in the public signature as an ignored compatibility parameter and
add a comment explaining that Jetty always uses `gpu_lidar`.

- [ ] **Step 4: Verify tests and Xacro expansion**

Run:

```bash
python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py
cd /home/winter24/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select velodyne_description
source install/setup.bash
xacro "$(ros2 pkg prefix velodyne_description)/share/velodyne_description/urdf/example.urdf.xacro" > /tmp/velodyne-example.urdf
check_urdf /tmp/velodyne-example.urdf
```

Expected: tests pass, Xacro exits 0, and `check_urdf` reports a successfully parsed robot with all links.

- [ ] **Step 5: Commit**

```bash
git add velodyne_description/urdf velodyne_description/test
git commit -m "feat: port Velodyne sensors to Gazebo Sim lidar"
```

### Task 3: Create a Jetty world and bridge configuration

**Files:**
- Create: `velodyne_description/world/example.sdf`
- Create: `velodyne_description/config/bridge.yaml`
- Modify: `velodyne_description/CMakeLists.txt`
- Modify: `velodyne_description/test/test_gazebo_sim_port.py`

**Interfaces:**
- Consumes: three sensor topics `/velodyne_points`, `/velodyne_points2`, `/velodyne_points3`.
- Produces: Jetty world `default` and three GZ_TO_ROS PointCloud2 bridges.

- [ ] **Step 1: Add failing world and bridge tests**

Add tests that parse `world/example.sdf`, assert SDF version `1.12`, assert Physics, UserCommands, SceneBroadcaster and Sensors systems, and parse `config/bridge.yaml` to assert three `gz.msgs.PointCloudPacked` to `sensor_msgs/msg/PointCloud2` GZ_TO_ROS entries.

- [ ] **Step 2: Run and verify RED**

Run: `python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py -k 'world or bridge'`

Expected: failure because `example.sdf` and `bridge.yaml` do not exist.

- [ ] **Step 3: Add the Jetty world**

Create an SDF 1.12 world named `default` with these systems:

```xml
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
```

Include a directional light, a static ground plane and three static boxes at different ranges so each lidar produces non-empty returns.

- [ ] **Step 4: Add exact bridge mappings**

Create `config/bridge.yaml` with three entries following this complete schema:

```yaml
- topic_name: /velodyne_points
  ros_type_name: sensor_msgs/msg/PointCloud2
  gz_type_name: gz.msgs.PointCloudPacked
  lazy: false
  direction: GZ_TO_ROS
- topic_name: /velodyne_points2
  ros_type_name: sensor_msgs/msg/PointCloud2
  gz_type_name: gz.msgs.PointCloudPacked
  lazy: false
  direction: GZ_TO_ROS
- topic_name: /velodyne_points3
  ros_type_name: sensor_msgs/msg/PointCloud2
  gz_type_name: gz.msgs.PointCloudPacked
  lazy: false
  direction: GZ_TO_ROS
```

Install `config/` from CMake.

- [ ] **Step 5: Verify GREEN and SDF validity**

Run:

```bash
python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py
gz sdf -k velodyne_description/world/example.sdf
```

Expected: pytest passes and `gz sdf -k` reports no errors.

- [ ] **Step 6: Commit**

```bash
git add velodyne_description/world/example.sdf velodyne_description/config velodyne_description/CMakeLists.txt velodyne_description/test
git commit -m "feat: add Gazebo Sim world and point cloud bridges"
```

### Task 4: Replace the Classic example launch

**Files:**
- Modify: `velodyne_description/launch/example-launch.py`
- Modify: `velodyne_description/test/test_gazebo_sim_port.py`

**Interfaces:**
- Consumes: installed `example.sdf`, example Xacro, `bridge.yaml`, and RViz configuration.
- Produces: launch arguments `rviz` (default `true`) and `headless` (default `false`), simulator process, robot spawn, state publisher, bridge, and optional RViz.

- [ ] **Step 1: Add a failing launch-description test**

Import the launch file by path, call `generate_launch_description()`, stringify its entities, and assert it contains nodes from `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, and `rviz2`; reject `gazebo_msgs/SpawnEntity`, `libgazebo_ros_factory.so`, executable `gazebo`, and `GAZEBO_MODEL_PATH`.

- [ ] **Step 2: Run and verify RED**

Run: `python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py -k launch`

Expected: failure showing Classic spawn and executable tokens.

- [ ] **Step 3: Implement the Jetty launch graph**

Use `Command(['xacro ', xacro_file])` as the `robot_description`, include `/opt/ros/lyrical/share/ros_gz_sim/launch/gz_sim.launch.py` through `get_package_share_directory('ros_gz_sim')` with `gz_args='-r ' + world`, create `robot_state_publisher`, spawn with `Node(package='ros_gz_sim', executable='create', parameters=[{'name': 'velodyne_description', 'topic': 'robot_description', 'z': 0.1}])`, and start `Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[{'config_file': bridge_config}])`. Guard RViz with `IfCondition(LaunchConfiguration('rviz'))` and set `use_sim_time` for ROS nodes.

- [ ] **Step 4: Verify launch graph without starting the simulator**

Run:

```bash
python3 -m pytest -q velodyne_description/test/test_gazebo_sim_port.py
cd /home/winter24/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select velodyne_description
source install/setup.bash
ros2 launch velodyne_description example-launch.py --show-args
```

Expected: tests pass and launch reports `rviz` and `headless` arguments without import errors.

- [ ] **Step 5: Commit**

```bash
git add velodyne_description/launch velodyne_description/test
git commit -m "feat: launch Velodyne example with ros_gz"
```

### Task 5: Verify runtime and document migration

**Files:**
- Modify: `README.md`
- Modify: `velodyne_description/CHANGELOG.rst`

**Interfaces:**
- Consumes: completed Jetty port.
- Produces: documented install/build/launch commands and verified PointCloud2 output.

- [ ] **Step 1: Run the full static and package test suite**

```bash
cd /home/winter24/ros2_ws
env -i HOME="$HOME" USER="$USER" PATH=/opt/ros/lyrical/bin:/usr/local/bin:/usr/bin:/bin bash --noprofile --norc -c '
  source /opt/ros/lyrical/setup.bash
  colcon build --packages-up-to velodyne_simulator
  source install/setup.bash
  colcon test --packages-select velodyne_description velodyne_gazebo_plugins velodyne_simulator
  colcon test-result --verbose
'
```

Expected: all three packages build and zero test failures.

- [ ] **Step 2: Run bounded end-to-end simulation verification**

Start `ros2 launch velodyne_description example-launch.py rviz:=false headless:=true` in its own process group. With a 45-second deadline, run:

```bash
timeout 45 ros2 topic echo --once /velodyne_points sensor_msgs/msg/PointCloud2
```

Expected: exit 0 with `header.frame_id: velodyne`, nonzero `width`, and point fields including `x`, `y`, and `z`. Terminate the launch process group afterward and verify no `gz sim`, `parameter_bridge`, or example launch process remains.

- [ ] **Step 3: Build the entire workspace in a clean Lyrical environment**

```bash
cd /home/winter24/ros2_ws
env -i HOME="$HOME" USER="$USER" PATH=/opt/ros/lyrical/bin:/usr/local/bin:/usr/bin:/bin bash --noprofile --norc -c '
  source /opt/ros/lyrical/setup.bash
  colcon build --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5
'
```

Expected: Velodyne packages finish without `gazeboConfig.cmake`, `gazebo_devConfig.cmake`, or Gazebo Classic errors. Any unrelated package failure must be reported separately and must not be hidden by skipping packages.

- [ ] **Step 4: Document usage and the VLP-32C limitation**

Update `README.md` with the supported platform, `sudo apt install ros-lyrical-ros-gz`, clean-environment build command, example launch command, three ROS point-cloud topics, and the uniform VLP-32C vertical-angle limitation. Add a dated changelog entry summarizing the Jetty migration and removal of Classic support.

- [ ] **Step 5: Re-run verification after documentation changes**

Run `git diff --check`, the full pytest file, and `colcon test-result --verbose` again.

Expected: no whitespace errors and zero test failures.

- [ ] **Step 6: Commit**

```bash
git add README.md velodyne_description/CHANGELOG.rst
git commit -m "docs: document Gazebo Sim Jetty migration"
```
