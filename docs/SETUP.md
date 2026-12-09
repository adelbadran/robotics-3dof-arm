# Setup guide

Clone, build, run. Every team member follows the same steps so
all machines match.

Prerequisite: ROS + Gazebo already installed on your Linux VM.
Quick check: `roscore` starts and `gazebo` opens.

## Step 1 — Create the workspace

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws
catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

`catkin_make` creates `build/` (compile output) and `devel/`
(environment files) next to `src/`. Building the empty workspace
once proves your ROS install works before the project is added.

## Step 2 — Clone the project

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

The build generates the Python classes for `ArmStatus` and
`MoveToPose` from `msg/` and `srv/`, and installs the nodes in
`scripts/`.

## Step 5 — Verify

```bash
rosmsg show robotics_3dof_arm/ArmStatus
rossrv show robotics_3dof_arm/MoveToPose
roslaunch robotics_3dof_arm arm_simulation.launch
```

Expected: both definitions print, and Gazebo opens with the
world loaded. The nodes start and log their names; the arm model
and control logic land module by module (see TASKS.md).

## Step 6 — Start working

```bash
cd ~/catkin_ws/src/robotics-3dof-arm
git checkout -b feature/<your-name>-<short-topic>
```

Write your module, rebuild with `catkin_make`, test, commit in
small steps, push, and open a pull request to `main`.

## Troubleshooting

- `catkin_make` cannot find a package: run
  `rosdep install --from-paths src --ignore-src -r -y` again and
  rebuild.
- `rosmsg show` says unknown package: you forgot
  `source ~/catkin_ws/devel/setup.bash` in this terminal.
- Gazebo opens black or crashes in the VM: enable 3D acceleration
  in the VM display settings, or run
  `export LIBGL_ALWAYS_SOFTWARE=1` before launching.
- Python import errors for `skfuzzy`: rerun Step 3.

## VM notes

- RAM 4 GB minimum, 8 GB recommended; 2+ CPUs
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
