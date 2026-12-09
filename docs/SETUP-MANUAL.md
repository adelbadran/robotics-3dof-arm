# Setup guide — detailed, build everything by hand

No cloning a ready-made project. Each step creates one piece
yourself, so you understand what every file does. The result is
identical to the clone version ([SETUP-CLONE.md](SETUP-CLONE.md)).

Prerequisite: ROS + Gazebo already installed on your Linux VM.
Check: `roscore` starts and `gazebo` opens.

## Step 1 — Create the workspace

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws
catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

`catkin_make` creates `build/` (compile output) and `devel/`
(environment files) next to `src/`.

## Step 2 — Create the package

```bash
cd ~/catkin_ws/src
catkin_create_pkg robotics_3dof_arm rospy std_msgs sensor_msgs geometry_msgs message_generation
cd robotics_3dof_arm
```

This generates `package.xml` (package identity and dependencies)
and `CMakeLists.txt` (build rules).

## Step 3 — Create the folders

```bash
mkdir -p msg srv scripts config launch worlds tests
```

- `msg/` — custom message definitions
- `srv/` — custom service definitions
- `scripts/` — Python nodes
- `config/` — YAML parameters
- `launch/` — launch files
- `worlds/` — Gazebo world files
- `tests/` — test scripts

## Step 4 — Define the message and service

Create `msg/ArmStatus.msg` — the arm state the controller publishes:

```
Header header
float64[3] joint_angles
float64[3] joint_velocities
geometry_msgs/Point end_effector_position
bool is_moving
```

Create `srv/MoveToPose.srv` — above `---` is the request, below
is the response:

```
float64[3] target_joint_angles
---
bool success
string message
```

## Step 5 — Tell CMake about them

Edit `CMakeLists.txt`:

1. `add_message_files(FILES ArmStatus.msg)`
2. `add_service_files(FILES MoveToPose.srv)`
3. `generate_messages(DEPENDENCIES std_msgs geometry_msgs)`
4. `catkin_package(CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs message_runtime)`
5. `catkin_install_python` for the three scripts in `scripts/`
6. `install(DIRECTORY launch config worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})`

Edit `package.xml`: `message_generation` as build dependency,
`message_runtime` as exec dependency, plus exec dependencies for
`gazebo_ros`, `controller_manager`, `joint_state_controller`,
`effort_controllers`, `robot_state_publisher`, `xacro`.

## Step 6 — Create the Python nodes

```bash
touch scripts/arm_controller_node.py scripts/user_commander_node.py scripts/fuzzy_core.py
chmod +x scripts/*.py
```

Each node starts with `#!/usr/bin/env python3`, calls
`rospy.init_node(...)`, logs its name, and spins. `fuzzy_core.py`
holds the fuzzy logic functions.

## Step 7 — Create the config files

```bash
touch config/controllers.yaml config/fuzzy_config.yaml config/poses.yaml
```

- `controllers.yaml` — ros_control joint controllers (start with
  `joint_state_controller` at 50 Hz)
- `fuzzy_config.yaml` — error/output ranges for the fuzzy system
- `poses.yaml` — named demo poses (joint angles in radians)

## Step 8 — Create the launch file and world

`launch/arm_simulation.launch` includes Gazebo's empty world
launch with our world file:

```xml
<launch>
  <arg name="world" default="$(find robotics_3dof_arm)/worlds/arm_world.world"/>
  <include file="$(find gazebo_ros)/launch/empty_world.launch">
    <arg name="world_name" value="$(arg world)"/>
  </include>
</launch>
```

`worlds/arm_world.world` is an SDF world including `ground_plane`
and `sun` models.

## Step 9 — Install Python dependencies

```bash
pip3 install numpy scikit-fuzzy matplotlib pyyaml
```

## Step 10 — Build and verify

```bash
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
rosmsg show robotics_3dof_arm/ArmStatus
rossrv show robotics_3dof_arm/MoveToPose
roslaunch robotics_3dof_arm arm_simulation.launch
```

All three must succeed. Your hand-built project now matches the
repository exactly.

## Step 11 — Connect to GitHub

```bash
git --version || sudo apt install -y git
cd ~/catkin_ws/src/robotics_3dof_arm
git init
git add .
git commit -m "Initial package structure"
git branch -M main
git remote add origin https://github.com/adelbadran/robotics-3dof-arm.git
git push -u origin main
```

## VM notes

- 3D acceleration enabled in VM display settings (Gazebo needs it)
- Gazebo opens black or crashes: `export LIBGL_ALWAYS_SOFTWARE=1`
- RAM 4 GB minimum, 8 GB recommended
