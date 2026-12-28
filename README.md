<div align="center">

# Fuzzy-Logic Control of a 3-DOF Robotic Arm

### ROS 1 Noetic · Gazebo · Mamdani Fuzzy Control · Real Joint Feedback

[![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&logoColor=white)](https://wiki.ros.org/noetic)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A three-degree-of-freedom robotic arm simulated in Gazebo and controlled
joint-by-joint by a 49-rule Mamdani fuzzy controller, with gravity
compensation, velocity damping and closed-loop real joint feedback.

[Source Code](https://github.com/adelbadran/robotics-3dof-arm) ·
[Project Files](https://drive.google.com/drive/folders/1YwF0JkM-hXEh5KwRgqjproNZZcJbahkZ) ·
[License](LICENSE)

<img src="docs/screenshots/gazebo.svg" alt="3-DOF robotic arm in Gazebo" width="100%">

</div>

## Overview

We built a 3-DOF arm (base, shoulder, elbow) as a Xacro model running in
Gazebo under `gazebo_ros_control` effort controllers. You type a pose
name — `home`, `pick` or `place` — and the arm moves there under fuzzy
control. A pose counts as reached only when the **measured** joint
angles from `/joint_states` are all within **0.02 rad** of the target,
so success is decided by real feedback, not by the command that was sent.

## What We Built

- **Robot model** — Xacro arm with three revolute joints, effort
  transmissions, collision cylinders and cylinder inertia.
- **Fuzzy controller** — 49-rule Mamdani engine (7 triangular sets:
  NB, NM, NS, ZE, PS, PM, PB) running per joint at 50 Hz, plus gravity
  compensation and velocity damping.
- **Real joint feedback** — the control loop and the success check both
  read `/joint_states`; if feedback is lost for over 5 s the request
  fails instead of reporting a false success.
- **Custom interfaces** — `MoveToPose.srv` for pose requests and
  `ArmStatus.msg` publishing measured angles and state.
- **Terminal commander** — type a pose name, get a success/failure reply;
  unknown poses are rejected without moving the arm.
- **One launch file** — Gazebo, the model, the controllers and the
  control node all start together.

## Screenshots

| Home | Pick | Place |
| :---: | :---: | :---: |
| <img src="docs/screenshots/home.svg" alt="Arm at home pose" width="100%"> | <img src="docs/screenshots/pick.svg" alt="Arm at pick pose" width="100%"> | <img src="docs/screenshots/place.svg" alt="Arm at place pose" width="100%"> |
| `home` — `[0.0, 0.0, 0.0]` | `pick` — `[0.6, 1.3, 1.4]` | `place` — `[-0.6, 1.1, 1.2]` |

**ROS node graph (`rqt_graph`, Nodes/Topics)**

<img src="docs/screenshots/rqt-graph.svg" alt="ROS node and topic graph" width="100%">

**Joint response, home → pick (recorded `/joint_states`)**

<img src="docs/screenshots/joint-response.svg" alt="Joint response curves" width="100%">

## How It Works

```text
user_commander_node ──/move_to_pose──▶ arm_controller_node
                                            │  fuzzy effort (50 Hz)
                                            ▼
                                    effort controllers
                                            │
                                            ▼
                                      Gazebo arm
                                            │  /joint_states
                                            └──▶ back to controller
```

1. The commander sends the pose name through the `/move_to_pose` service.
2. The controller loads the target angles from the Parameter Server
   (`config/poses.yaml`) and validates them against the joint limits.
3. For each joint it computes the error and error rate from the measured
   `/joint_states`, runs the fuzzy engine, adds gravity compensation,
   subtracts velocity damping, and publishes the effort command.
4. It repeats at 50 Hz until every joint is within 0.02 rad of target
   (success), the 25 s timeout expires, or feedback is lost (failure).
5. Measured angles and state are published on `/arm_status`.

**Fuzzy details:** error and error rate are scaled onto [-1, 1]; seven
triangular membership functions cover each input and the output, giving
a 7×7 = 49-rule base. Inference is Mamdani (min/max) and
defuzzification is the centroid method. Sample check: error = 1.0 rad,
error rate = 0 gives an effort of **0.5957** for joint 2 scaling.

**Robot details:** link lengths 0.30 / 0.25 / 0.20 m, masses
1.0 / 0.6 / 0.3 kg. Joint limits are ±3.14 rad (base) and ±2.35 rad
(shoulder, elbow), with effort limits 20 / 20 / 10.

## Project Structure

```text
robotics-3dof-arm/                  # this repository = the ROS package
├── CMakeLists.txt                  # catkin build rules
├── package.xml                     # package manifest and dependencies
├── README.md
├── LICENSE
├── config/
│   ├── controllers.yaml            # ros_control controllers
│   ├── fuzzy_config.yaml           # fuzzy scaling, tolerance, gravity
│   └── poses.yaml                  # named poses (home / pick / place)
├── docs/screenshots/               # README screenshots
├── launch/
│   └── arm_simulation.launch       # one-command start-up
├── msg/
│   └── ArmStatus.msg               # measured angles + state
├── scripts/
│   ├── arm_controller_node.py      # service server + control loop
│   ├── fuzzy_core.py               # ROS-free fuzzy engine
│   ├── test_fuzzy_core.py          # fuzzy engine tests
│   └── user_commander_node.py      # terminal interface
├── srv/
│   └── MoveToPose.srv              # pose request service
├── tests/
│   └── test_arm_controller_node.py # controller tests
├── urdf/
│   └── arm_3dof.xacro              # robot model
└── worlds/
    └── arm_world.world             # Gazebo world
```

## How to Run

ROS 1 Noetic on Ubuntu 20.04. This repository is the ROS package
itself, so clone it inside the catkin workspace `src` folder:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

Start the simulation:

```bash
roslaunch robotics_3dof_arm arm_simulation.launch
```

In a second terminal, start the commander and type `home`, `pick`,
`place` or `quit`:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rosrun robotics_3dof_arm user_commander_node.py
```

## Results

| Test | Input | Observed | Result |
| --- | --- | --- | --- |
| Move to home | `home` | Reached home | ✅ Pass |
| Move to pick | `pick` | Reached pick | ✅ Pass |
| Move to place | `place` | Reached place | ✅ Pass |
| Invalid pose | `unknown` | "Unknown pose", arm did not move | ✅ Pass |
| Lost joint feedback | Stop simulation, request pose | Failure message | ✅ Pass |

Home → pick performance, measured from a recorded `/joint_states` rosbag:

| Joint | Rise Time (s) | Settling Time (s) | Overshoot (%) | Steady-State Error (rad) |
| --- | ---: | ---: | ---: | ---: |
| Joint 1 | 3.00 | 4.56 | 0.0 | 0.0053 |
| Joint 2 | 1.98 | 3.74 | 0.0 | 0.0042 |
| Joint 3 | 2.28 | 4.06 | 0.0 | 0.0035 |

All three joints reached the target with no overshoot and steady-state
error below 0.006 rad — well inside the 0.02 rad success tolerance.

## License

[MIT](LICENSE)
