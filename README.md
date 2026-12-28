# Robotics 3-DOF Arm

A 3-DOF robotic arm simulated in Gazebo and controlled with a
fuzzy-logic controller, built on ROS.

The arm has three revolute joints (base, shoulder, elbow). A
commander sends named target poses from `config/poses.yaml`, and a
fuzzy controller drives each joint to its target while the measured
arm state is published back for monitoring.

## Stack

- ROS (catkin) — nodes, messages, services
- Gazebo — physics simulation and visualization
- Python — controller, commander, fuzzy logic

## Quick start

Prerequisite: ROS + Gazebo installed on your Linux VM
(`roscore` starts, `gazebo` opens).

```bash
# 1. Workspace
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws && catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc && source ~/.bashrc

# 2. Clone
git --version || sudo apt install -y git
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git

# 3. Dependencies + build
pip3 install -r ~/catkin_ws/src/robotics-3dof-arm/requirements.txt
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

Verify the build:

```bash
rosmsg show robotics_3dof_arm/ArmStatus
rossrv show robotics_3dof_arm/MoveToPose
roslaunch robotics_3dof_arm arm_simulation.launch
```

In a second terminal, after sourcing the workspace:

```bash
rosrun robotics_3dof_arm user_commander_node.py
```

Type `home`, `pick`, `place`, or `wave`.

Setup guides: [clone version](docs/SETUP-CLONE.md) (fastest) or
[detailed manual version](docs/SETUP-MANUAL.md) (build every file
by hand).

## Project layout

```
robotics-3dof-arm/
├── package.xml                  ROS package definition
├── CMakeLists.txt               build rules
├── msg/ArmStatus.msg            arm state message
├── srv/MoveToPose.srv           move-to-pose service
├── scripts/
│   ├── arm_controller_node.py   controller node
│   ├── user_commander_node.py   commander node
│   └── fuzzy_core.py            fuzzy logic
├── config/
│   ├── controllers.yaml         ros_control joints
│   ├── fuzzy_config.yaml        fuzzy parameters
│   └── poses.yaml               demo poses
├── launch/arm_simulation.launch Gazebo + nodes
├── worlds/arm_world.world       Gazebo world
├── src/                         C++ sources if needed
├── tests/                       test scripts
├── docs/                        setup guides (clone + manual)
└── requirements.txt             Python dependencies
```

## Contributing

Work on a branch named `feature/<name>-<topic>`, commit in small
steps, and open a pull request to `main`. One review minimum
before merging. Pull `main` before starting new work.
## Project report

Fuzzy-Logic Control of a 3-DOF Robotic Arm in ROS and Gazebo — Team 11.

- Report: `robotics-report-review.pdf` (submitted with the project form)
- Project files (Drive): https://drive.google.com/drive/folders/1YwF0JkM-hXEh5KwRgqjproNZZcJbahkZ?usp=drive_link
