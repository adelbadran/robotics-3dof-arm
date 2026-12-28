# Fuzzy-Logic Control of a 3-DOF Robotic Arm in ROS and Gazebo

Team 11 — Robotics & Intelligent Systems, Faculty of Artificial Intelligence.
Supervising TA: Eng Ahmed Abdelalim.

A 3-DOF robotic arm (base, shoulder, elbow) simulated in Gazebo and
controlled by a Mamdani fuzzy-logic controller (7 levels, 49 rules)
with gravity compensation. Additional Feature **B — Real Joint
Feedback**: the controller verifies arrival from measured
`/joint_states` (success tolerance 0.02 rad) and publishes arm state
on `/arm_status`.

## Stack

- ROS 1 Noetic on Ubuntu 20.04 (catkin)
- Gazebo with `gazebo_ros_control` effort controllers
- Python — fuzzy controller, commander, status

## Workspace structure (Ubuntu)

The repository is the ROS package itself. Clone it inside the
catkin workspace `src` folder:

```
~/catkin_ws/
├── src/
│   └── robotics-3dof-arm/     <- this repository (package: robotics_3dof_arm)
│       ├── package.xml
│       ├── CMakeLists.txt
│       ├── config/            controllers.yaml, fuzzy_config.yaml, poses.yaml
│       ├── launch/            arm_simulation.launch
│       ├── msg/               ArmStatus.msg
│       ├── srv/               MoveToPose.srv
│       ├── scripts/           arm_controller_node.py, user_commander_node.py, fuzzy_core.py
│       ├── urdf/              arm_3dof.xacro
│       ├── worlds/            arm_world.world
│       ├── tests/
│       └── docs/              setup guides
├── build/
└── devel/
```

## Quick start

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
roslaunch robotics_3dof_arm arm_simulation.launch
```

In a second terminal:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rosrun robotics_3dof_arm user_commander_node.py
```

Required poses: `home` [0.0, 0.0, 0.0], `pick` [0.6, 1.3, 1.4],
`place` [-0.6, 1.1, 1.2]. Type a pose name, or `quit`.

Setup guides: [clone version](docs/SETUP-CLONE.md) or
[detailed manual version](docs/SETUP-MANUAL.md).

## Deliverables

- Project files (Drive): https://drive.google.com/drive/folders/1YwF0JkM-hXEh5KwRgqjproNZZcJbahkZ
- Video: https://drive.google.com/drive/folders/14P84xOyTWpslBKMMHwAAP16xZqUrcfJ9
- Screenshots: https://drive.google.com/drive/folders/1nbdY76OvcC23ls5Suez_gMSYK0rya8wr
- Source code: https://drive.google.com/drive/folders/1Uwh7XaPOWJVVYOLKWYZRBRCqXnAuk1Xs
- Report: https://drive.google.com/drive/folders/1N9dmQpyHNBTxMoUvfJkcnuLJuwVu8-I3
