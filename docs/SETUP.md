# Full setup — from empty VM to ready to write code

Team VMs already have ROS + Gazebo. Follow the steps in order.
At the end, the workspace builds and every project file exists —
you only write the code inside the TODO stubs.

## Step 1 — Create the workspace

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws
catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

`catkin_make` creates `build/` and `devel/` next to `src/`.

## Step 2 — Get the project

```bash
git --version || sudo apt install -y git
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git
```

## Step 3 — Install dependencies

```bash
pip3 install -r ~/catkin_ws/src/robotics-3dof-arm/requirements.txt
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
```

## Step 4 — Build

```bash
cd ~/catkin_ws && catkin_make
source devel/setup.bash
```

The build generates the `ArmStatus` message and `MoveToPose`
service Python classes from `msg/` and `srv/`.

## Step 5 — Verify

```bash
roscore
# second terminal:
rosmsg show robotics_3dof_arm/ArmStatus
rossrv show robotics_3dof_arm/MoveToPose
# third terminal:
gazebo
```

All commands must run without errors.

## What you now have

```
robotics-3dof-arm/
├── package.xml                  ROS package definition
├── CMakeLists.txt               build rules (messages, services, scripts)
├── msg/ArmStatus.msg            arm state message (ready)
├── srv/MoveToPose.srv           move-to-pose service (ready)
├── scripts/
│   ├── arm_controller_node.py   TODO stub — controller node
│   ├── user_commander_node.py   TODO stub — commander node
│   └── fuzzy_core.py            TODO stub — fuzzy logic
├── config/
│   ├── controllers.yaml         TODO — ros_control joints
│   ├── fuzzy_config.yaml        TODO — fuzzy parameters
│   └── poses.yaml               TODO — demo poses
├── launch/arm_simulation.launch TODO — Gazebo + nodes launch
├── worlds/arm_world.world       TODO — Gazebo world
├── src/                         C++ sources if needed (empty)
├── tests/                       test scripts go here
├── docs/                        this guide + report material
├── requirements.txt             Python dependencies
└── TASKS.md                     who builds what
```

## Step 6 — Start working

```bash
cd ~/catkin_ws/src/robotics-3dof-arm
git checkout -b feature/<your-name>-<short-topic>
```

Open your stub file, replace the TODO with your code, rebuild with
`catkin_make`, test, commit, push, open a pull request.

## VM notes

- 3D acceleration enabled in VM display settings (Gazebo needs it)
- Gazebo opens black or crashes: `export LIBGL_ALWAYS_SOFTWARE=1`
- RAM 4 GB minimum, 8 GB recommended
- Record your ROS distro in the team Notion page

## Fresh ROS install (only if ROS is missing)

Ubuntu 20.04 + ROS Noetic:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install -y ros-noetic-desktop-full python3-rosdep python3-pip build-essential
sudo rosdep init && rosdep update
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

Then start again from Step 1.
