<div align="center">

# Fuzzy-Logic Control of a 3-DOF Robotic Arm

### ROS 1 Noetic · Gazebo · Mamdani Fuzzy Control · Real Joint Feedback

[![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&logoColor=white)](https://wiki.ros.org/noetic)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Simulation-FF6C00)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A three-degree-of-freedom robotic arm simulated in Gazebo and controlled
joint-by-joint by a 49-rule Mamdani fuzzy controller with gravity
compensation, velocity damping and closed-loop real joint feedback.

[Source Code](https://github.com/adelbadran/robotics-3dof-arm) ·
[Project Files](https://drive.google.com/drive/folders/1YwF0JkM-hXEh5KwRgqjproNZZcJbahkZ) ·
[License](LICENSE)

<img src="docs/screenshots/gazebo.svg" alt="3-DOF robotic arm in Gazebo" width="720">

</div>

---

## Table of Contents

- [Overview](#overview)
- [Highlights](#highlights)
- [Screenshots](#screenshots)
- [System Architecture](#system-architecture)
- [Robot Model](#robot-model)
- [Fuzzy Logic Controller](#fuzzy-logic-controller)
- [Named Poses](#named-poses)
- [Project Structure](#project-structure)
- [Getting Started](#getting-started)
- [Usage](#usage)
- [Results](#results)
- [Limitations](#limitations)
- [License](#license)

## Overview

The arm is defined in Xacro with three revolute joints — base, shoulder
and elbow — effort transmissions and the `gazebo_ros_control` plugin.
Named poses are stored on the ROS Parameter Server and requested through
a custom `/move_to_pose` service. For every joint, the controller reads
the measured position and velocity from `/joint_states`, computes a
fuzzy effort command, adds gravity compensation, subtracts velocity
damping, and publishes the result to the joint's effort controller.

A pose is reported as reached only when fresh `/joint_states` feedback
shows **every joint within 0.02 rad of its target**. If feedback is lost
for more than 5 seconds, the request fails instead of falsely reporting
success.

## Highlights

- **49-rule Mamdani fuzzy controller** — 7 triangular membership
  functions (NB, NM, NS, ZE, PS, PM, PB) for error, error rate and output
- **Gravity compensation + velocity damping** on top of the fuzzy output
- **Real joint feedback** closes the loop and decides success
  (tolerance 0.02 rad, timeout 25 s)
- **Custom interfaces** — `ArmStatus.msg` and `MoveToPose.srv`
- **One-command start-up** — model, controllers and nodes from a
  single launch file
- **Validated requests** — unknown poses, malformed values and
  out-of-limit targets are rejected without moving the arm

## Screenshots

| Home | Pick | Place |
| :---: | :---: | :---: |
| <img src="docs/screenshots/home.svg" alt="Arm at home pose" width="260"> | <img src="docs/screenshots/pick.svg" alt="Arm at pick pose" width="260"> | <img src="docs/screenshots/place.svg" alt="Arm at place pose" width="260"> |
| `home` — `[0.0, 0.0, 0.0]` | `pick` — `[0.6, 1.3, 1.4]` | `place` — `[-0.6, 1.1, 1.2]` |

**ROS node graph (`rqt_graph`, Nodes/Topics)**

<img src="docs/screenshots/rqt-graph.svg" alt="ROS node and topic graph" width="820">

**Joint response, home → pick (recorded `/joint_states`)**

<img src="docs/screenshots/joint-response.svg" alt="Joint response curves" width="820">

## System Architecture

```text
┌──────────────────────┐   /move_to_pose    ┌──────────────────────┐
│  user_commander_node │ ─────────────────▶ │  arm_controller_node │
│   (terminal input)   │ ◀───────────────── │   (fuzzy control)    │
└──────────────────────┘   success/message  └──────────┬───────────┘
                                                       │ effort commands
                              /poses (Parameter Server)│
                              /arm_status (measured)   ▼
                                            ┌──────────────────────┐
                                            │  effort controllers  │
                                            │     (ros_control)    │
                                            └──────────┬───────────┘
                                                       ▼
                                            ┌──────────────────────┐
                                            │   Gazebo + Xacro     │
                                            │   3-DOF arm model    │
                                            └──────────┬───────────┘
                                                       │ /joint_states
                                                       └──── feedback ────┐
                                                                          ▼
                                                              arm_controller_node
```

1. The user types a pose name in `user_commander_node`.
2. The commander calls `/move_to_pose` (`MoveToPose.srv`:
   `pose_name` in, `success` and `message` out).
3. `arm_controller_node` looks the pose up on the Parameter Server
   (`/poses`, loaded from `config/poses.yaml`) and validates it.
4. At 50 Hz it computes fuzzy effort per joint from `/joint_states`
   feedback and publishes `std_msgs/Float64` commands to
   `/jointX_effort_controller/command`.
5. `joint_state_controller` publishes the real joint positions and
   velocities on `/joint_states` at 50 Hz, closing the loop.
6. Measured angles and controller state (idle/moving) are published on
   `/arm_status` (`ArmStatus.msg`) every 0.1 s.

## Robot Model

A fixed `base_link` anchored to the world, plus three moving links.
Each link has detailed visual geometry but a single simple cylinder for
collision, which keeps physics fast and stable. Inertial properties use
the solid-cylinder formulas about the link centre:
`Ixx = Iyy = m(3r² + l²)/12` and `Izz = mr²/2`. Every joint has damping
0.5 and a `SimpleTransmission` with
`hardware_interface/EffortJointInterface`, exposed to ros_control by the
`gazebo_ros_control` plugin.

| Joint | Parent → Child | Axis | Lower (rad) | Upper (rad) | Effort | Velocity |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| joint1 | base_link → link1 | Z (base) | -3.14 | 3.14 | 20 | 2.0 |
| joint2 | link1 → link2 | Y (shoulder) | -2.35 | 2.35 | 20 | 2.0 |
| joint3 | link2 → link3 | Y (elbow) | -2.35 | 2.35 | 10 | 2.0 |

Link lengths are 0.30 m, 0.25 m and 0.20 m, with masses 1.0, 0.6 and
0.3 kg; the base is 0.10 m high and 2.0 kg.

## Fuzzy Logic Controller

Each joint is controlled independently by the same ROS-free fuzzy
engine (`scripts/fuzzy_core.py`):

- **Inputs** — position error `e = target − measured angle` and error
  rate `de = −measured joint velocity`, clamped and scaled onto
  [-1, 1] using the bounds in `config/fuzzy_config.yaml`
  (error `real_max` 3.14 rad for joint1, 2.35 rad for joint2/joint3;
  error-rate `real_max` 15.0 rad/s; output `real_max` 1.4).
- **Membership functions** — seven triangular sets
  (NB, NM, NS, ZE, PS, PM, PB) centred at
  -1, -2/3, -1/3, 0, 1/3, 2/3, 1 with half-width 1/3, for error,
  error rate and output alike: a 7×7 = **49-rule** base.
- **Inference** — Mamdani: a rule fires with strength
  `min(μe, μde)`; strengths for the same output term combine with `max`.
- **Defuzzification** — centroid (height) method over output centres,
  `u = Σ(strengthᵢ × centreᵢ) / Σ(strengthᵢ)`, scaled back by the
  output `real_max`.
- **Compensation** — gravity compensation is added for joint2/joint3,
  velocity damping (0.02 × velocity) is subtracted, and the final
  effort is clamped to the joint effort limits (20, 20, 10).

> **Sample check:** error = 1.0 rad, error rate = 0, joint2 scaling
> gives a positive effort of **0.5957**.

## Named Poses

Stored in `config/poses.yaml` as `[joint1, joint2, joint3]` in radians
and loaded onto the Parameter Server by the launch file:

| Pose | Joint 1 (rad) | Joint 2 (rad) | Joint 3 (rad) |
| --- | ---: | ---: | ---: |
| `home` | 0.0 | 0.0 | 0.0 |
| `pick` | 0.6 | 1.3 | 1.4 |
| `place` | -0.6 | 1.1 | 1.2 |

## Project Structure

```text
robotics-3dof-arm/                  # this repository = the ROS package
├── CMakeLists.txt                  # catkin build rules
├── package.xml                     # package manifest and dependencies
├── requirements.txt                # Python dependencies
├── README.md
├── LICENSE
├── config/
│   ├── controllers.yaml            # ros_control controllers
│   ├── fuzzy_config.yaml           # fuzzy scaling, tolerance, gravity
│   └── poses.yaml                  # named poses (home / pick / place)
├── docs/
│   ├── SETUP.md                    # setup guide
│   ├── SETUP-CLONE.md              # clone-based setup
│   ├── SETUP-MANUAL.md             # manual setup
│   └── screenshots/                # README screenshots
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

## Getting Started

**Stack:** ROS 1 Noetic on Ubuntu 20.04 (catkin), Gazebo with
`gazebo_ros_control` effort controllers, Python 3.

This repository is the ROS package itself, so clone it inside the
catkin workspace `src` folder:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## Usage

Start the simulation — Gazebo, the arm model, the controllers and
`arm_controller_node` all come up from one launch file:

```bash
roslaunch robotics_3dof_arm arm_simulation.launch
```

In a second terminal, start the commander:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rosrun robotics_3dof_arm user_commander_node.py
```

Type a pose name — `home`, `pick` or `place` — or `quit` to exit.
Useful checks while it runs:

```bash
rosnode list                  # running nodes
rqt_graph                     # node/topic graph
rostopic echo /arm_status     # measured angles + state
rostopic echo /joint_states   # real joint feedback
```

## Results

| ID | Test | Input | Expected | Observed | Result |
| --- | --- | --- | --- | --- | --- |
| T1 | Move to home | `home` | Reaches home | Success | ✅ Pass |
| T2 | Move to pick | `pick` | Reaches pick | Success | ✅ Pass |
| T3 | Move to place | `place` | Reaches place | Success | ✅ Pass |
| T4 | Invalid pose | `unknown` | Rejected | "Unknown pose", arm did not move | ✅ Pass |
| T5 | Lost joint feedback | Stop simulation, then request pose | Failure message | Lost `/joint_states` feedback | ✅ Pass |

Controller performance for the home → pick motion, measured from a
recorded `/joint_states` rosbag:

| Joint | Rise Time (s) | Settling Time (s) | Overshoot (%) | Steady-State Error (rad) |
| --- | ---: | ---: | ---: | ---: |
| Joint 1 | 3.00 | 4.56 | 0.0 | 0.0053 |
| Joint 2 | 1.98 | 3.74 | 0.0 | 0.0042 |
| Joint 3 | 2.28 | 4.06 | 0.0 | 0.0035 |

All three joints reached the pick target with no overshoot and
steady-state error below 0.006 rad — well inside the 0.02 rad success
tolerance.

## Limitations

- Joints are controlled independently: no full dynamic coupling model
  and no trajectory planning.
- Speed is uneven between poses because gravity compensation assists
  motion toward upright and opposes motion away from it, so returning
  `home` is faster than moving to `pick`/`place`.
- Performance was measured for one home → pick motion only.

## License

This project is licensed under the [MIT License](LICENSE).
