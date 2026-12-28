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
- [Interfaces Reference](#interfaces-reference)
- [Configuration Reference](#configuration-reference)
- [Control Loop in Detail](#control-loop-in-detail)
- [Validation and Failure Modes](#validation-and-failure-modes)
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)
- [Tuning Guide](#tuning-guide)
- [Design Decisions](#design-decisions)
- [Limitations](#limitations)
- [Future Work](#future-work)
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

## Interfaces Reference

### Service: `/move_to_pose` (`MoveToPose.srv`)

| Direction | Field | Type | Meaning |
| --- | --- | --- | --- |
| Request | `pose_name` | `string` | Named pose to move to (`home`, `pick`, `place`) |
| Response | `success` | `bool` | `true` only when fresh feedback proves every joint is within tolerance |
| Response | `message` | `string` | Human-readable result or failure reason |

Call it directly without the commander:

```bash
rosservice call /move_to_pose "pose_name: 'pick'"
```

### Topic: `/arm_status` (`ArmStatus.msg`, 10 Hz)

| Field | Type | Meaning |
| --- | --- | --- |
| `j1`, `j2`, `j3` | `float64` | Measured joint angles in radians, taken from `/joint_states` |
| `state` | `string` | `idle` or `moving` |

### Topics

| Topic | Type | Publisher | Subscriber | Rate |
| --- | --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_controller` | `arm_controller`, `robot_state_publisher` | 50 Hz |
| `/jointX_effort_controller/command` | `std_msgs/Float64` | `arm_controller` | effort controller of joint X | 50 Hz while moving |
| `/arm_status` | `ArmStatus` | `arm_controller` | any monitor | 10 Hz |

### Parameters (Parameter Server)

| Parameter | Source file | Contents |
| --- | --- | --- |
| `/poses` | `config/poses.yaml` | Named poses as `[joint1, joint2, joint3]` radians |
| `/fuzzy` | `config/fuzzy_config.yaml` | Tolerance, timeout, gravity data, per-joint scaling and damping |
| controller definitions | `config/controllers.yaml` | `joint_state_controller` plus one effort controller per joint |

Inspect them live with `rosparam list` and `rosparam get /poses`.

## Configuration Reference

All tuning lives in `config/fuzzy_config.yaml` — no recompilation needed,
just relaunch:

| Key | Value | Effect |
| --- | --- | --- |
| `fuzzy.tolerance_rad` | 0.02 | Maximum per-joint error (rad) that still counts as "reached" |
| `fuzzy.timeout_sec` | 25.0 | A move that has not converged by then fails with a timeout |
| `fuzzy.gravity.acceleration` | 9.81 | Gravity used by the compensation model (m/s²) |
| `fuzzy.gravity.link2_mass` / `link3_mass` | 0.6 / 0.3 kg | Link masses in the gravity model |
| `fuzzy.gravity.link2_length` / `link3_length` | 0.25 / 0.20 m | Link lengths in the gravity model |
| `fuzzy.jointX.error.real_max` | 3.14 (j1), 2.35 (j2, j3) | Error that maps to the edge of the fuzzy universe |
| `fuzzy.jointX.error_rate.real_max` | 15.0 | Error rate (rad/s) that maps to the universe edge |
| `fuzzy.jointX.output.real_max` | 1.4 | Effort produced by a full-scale fuzzy output |
| `fuzzy.jointX.velocity_damping` | 0.02 | Effort subtracted per rad/s of measured joint velocity |

Poses are edited in `config/poses.yaml`; every value must stay inside the
joint limits (joint1 ±3.14 rad, joint2/joint3 ±2.35 rad) or the request
is rejected before any motion.

## Control Loop in Detail

One move, end to end:

1. **Request** — the commander (or any service client) sends a pose name
   to `/move_to_pose`.
2. **Validation** — the controller checks the name exists in `/poses`,
   that it holds exactly three finite numbers, and that each target is
   inside its joint limits. Any failure returns `success: false`
   immediately and the arm does not move.
3. **Feedback check** — the move only starts from fresh `/joint_states`
   data; stale or missing feedback fails the request instead of driving
   the arm blind.
4. **50 Hz loop** — for each joint independently:
   - error `e = target − measured angle`,
     error rate `de = −measured velocity`;
   - both are clamped and scaled onto [-1, 1];
   - the 49-rule Mamdani engine fuzzifies, infers with min/max and
     defuzzifies by centroid;
   - gravity compensation (joint2/joint3) is added and velocity
     damping subtracted;
   - the result is clamped to the joint effort limit and published as
     `std_msgs/Float64` to that joint's effort controller.
5. **Success** — when fresh feedback shows all three joints within
   0.02 rad of target, the service returns `success: true`.
6. **Failure exits** — 25 s timeout, or feedback lost for more than
   5 s, both return `success: false` with the reason in `message`.

Because success is decided by measured feedback — not by elapsed time or
by the commanded values — a blocked or stalled arm can never be reported
as having reached its pose.

## Validation and Failure Modes

| Situation | Behaviour |
| --- | --- |
| Unknown pose name | Rejected, `success: false`, no motion |
| Pose with wrong length or non-numeric values | Rejected before motion |
| Target outside joint limits | Rejected before motion |
| No `/joint_states` feedback at start | Request fails, arm is not driven blind |
| Feedback lost mid-move (> 5 s) | Move aborted with failure message |
| Target not reached within 25 s | Timeout failure message |
| Gazebo paused / simulation stopped | Feedback stops updating, so the move fails safely |

## Testing

The fuzzy engine is ROS-free (`scripts/fuzzy_core.py`), so it is unit
tested without a running simulation:

```bash
cd ~/catkin_ws/src/robotics-3dof-arm
python3 -m pytest scripts/test_fuzzy_core.py tests/ -v
```

Coverage includes membership-function values at the centres and edges,
rule firing and aggregation, centroid defuzzification, output scaling,
the documented sample check (error 1.0 rad, error rate 0 → effort
0.5957 for joint2 scaling), and controller-level request validation.

Manual end-to-end check after launching: run `home`, then `pick`, then
`place`, then an invalid name such as `unknown`, watching
`rostopic echo /arm_status` in parallel — the state flips to `moving`,
the measured angles converge to the pose values, and the invalid request
is rejected without motion.

## Troubleshooting

| Symptom | Likely cause and fix |
| --- | --- |
| `Resource not found: xacro` / `gazebo_ros` | Missing ROS packages — install `ros-noetic-xacro`, `ros-noetic-gazebo-ros`, `ros-noetic-gazebo-ros-control`, `ros-noetic-controller-manager`, `ros-noetic-joint-state-controller`, `ros-noetic-effort-controllers`, `ros-noetic-robot-state-publisher` |
| `failed to contact master` | The launch file is not running — start `roslaunch` first and wait for Gazebo before the commander |
| "already exists" node errors | A previous launch is still alive — stop it (`pkill -f arm_simulation.launch; pkill gzserver; pkill gzclient`) and launch once |
| Arm moves slowly or unevenly | Expected: gravity compensation assists motion toward upright and opposes motion away from it, so `home` is faster than `pick`/`place`; a loaded VM also slows Gazebo physics |
| Move times out | Check `/joint_states` is updating (`rostopic hz /joint_states`, expect ~50 Hz) and that Gazebo is not paused |
| Package not found after cloning | The repo must sit in `~/catkin_ws/src/`, then `catkin_make` and `source devel/setup.bash` in every new terminal |

## Tuning Guide

Change one variable at a time in `config/fuzzy_config.yaml`, relaunch,
and re-run the same `home → pick` motion so results stay comparable:

- **Faster response** — raise `output.real_max` in small steps; watch for
  overshoot and oscillation near the target.
- **Softer arrival** — raise `velocity_damping`; too much makes the arm
  sluggish and can stall it short of the tolerance band.
- **Earlier/later saturation** — lower `error.real_max` makes the
  controller react strongly to smaller errors; raise it for gentler
  behaviour far from the target.
- **Success strictness** — lower `tolerance_rad` for a tighter finish,
  but keep it above the steady-state error the loop actually achieves
  (measured below 0.006 rad) or moves will time out.

## Design Decisions

- **Effort control, not position control** — the fuzzy controller outputs
  torque-like effort, which is what makes gravity compensation and
  velocity damping meaningful additions on top of the fuzzy output.
- **Independent joint controllers** — one shared fuzzy engine instance
  per joint keeps the design simple and the rule base interpretable,
  at the cost of ignoring dynamic coupling between links.
- **Feedback-decided success** — reaching a pose is proven by measured
  `/joint_states`, never assumed from commands or timers.
- **Configuration over code** — poses, scaling, tolerance, timeout and
  gravity data all live in YAML on the Parameter Server, so behaviour
  changes never require editing Python.
- **ROS-free fuzzy core** — `fuzzy_core.py` has no ROS imports, so the
  inference maths is unit-testable and reusable outside the simulation.
- **Simple collision geometry** — one cylinder per link keeps Gazebo
  physics fast and stable while visuals stay detailed.


## Limitations

- Joints are controlled independently: no full dynamic coupling model
  and no trajectory planning.
- Speed is uneven between poses because gravity compensation assists
  motion toward upright and opposes motion away from it, so returning
  `home` is faster than moving to `pick`/`place`.
- Performance was measured for one home → pick motion only.

## Future Work

- Trajectory planning between poses instead of independent joint moves
- Full dynamic model with coupling compensation
- Performance measurement across all pose pairs, not only home → pick
- Cartesian (end-effector) goals via inverse kinematics

## License

This project is licensed under the [MIT License](LICENSE).
