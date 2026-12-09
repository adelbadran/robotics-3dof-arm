# Setup guide — build everything by hand

No cloning a ready-made project. Each step below creates one piece
yourself, so you understand what every file does. Follow in order.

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
and `CMakeLists.txt` (build rules) for you.

## Step 3 — Create the folders

```bash
mkdir -p msg srv scripts config launch worlds tests
```

- `msg/` — custom message definitions
- `srv/` — custom service definitions
- `scripts/` — Python nodes
- `config/` — YAML parameters
- `launch/` — launch files that start everything together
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

Create `srv/MoveToPose.srv` — the request to move to a pose
(above `---` is the request, below is the response):

```
float64[3] target_joint_angles
---
bool success
string message
```

## Step 5 — Tell CMake about them

Open `CMakeLists.txt` and make these edits:

1. In `find_package`, keep the components you passed to
   `catkin_create_pkg`.
2. Uncomment and fill `add_message_files` with `ArmStatus.msg`.
3. Uncomment and fill `add_service_files` with `MoveToPose.srv`.
4. Uncomment `generate_messages` with dependencies `std_msgs`
   and `geometry_msgs`.
5. In `catkin_package`, set `CATKIN_DEPENDS` to include
   `message_runtime`.
6. Add `catkin_install_python` for the scripts you will write.

In `package.xml`, make sure `message_generation` is a build
dependency and `message_runtime` is an exec dependency.

## Step 6 — Create the Python nodes (empty for now)

```bash
touch scripts/arm_controller_node.py scripts/user_commander_node.py scripts/fuzzy_core.py
chmod +x scripts/*.py
```

Each file starts with `#!/usr/bin/env python3`. You write the
logic module by module (see TASKS.md).

## Step 7 — Create the config files

```bash
touch config/controllers.yaml config/fuzzy_config.yaml config/poses.yaml
```

- `controllers.yaml` — ros_control joint controllers
- `fuzzy_config.yaml` — fuzzy membership ranges and weights
- `poses.yaml` — named demo poses (joint angles)

## Step 8 — Create the launch file and world

```bash
touch launch/arm_simulation.launch worlds/arm_world.world
```

The launch file will start Gazebo, load the arm model, start the
controllers, and run the nodes. The world file defines the
simulation scene.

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
```

Both `rosmsg` and `rossrv` must print the definitions. That means
your package builds and the interfaces are generated.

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

From here: branch per feature, pull requests to `main`.

## VM notes

- 3D acceleration enabled in VM display settings (Gazebo needs it)
- Gazebo opens black or crashes: `export LIBGL_ALWAYS_SOFTWARE=1`
- RAM 4 GB minimum, 8 GB recommended
