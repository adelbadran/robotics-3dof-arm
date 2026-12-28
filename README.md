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

Controlling a robot arm joint is nonlinear: the gravity load changes with
posture, the links are coupled, and a controller tuned for one pose can be
sluggish or oscillatory in another. Fuzzy logic fits this problem because
expert rules — *"if the error is large and the joint is not already rushing
back, push hard; if the error is small, push gently"* — can be encoded
directly, without an exact dynamic model.

We built a 3-DOF arm (base, shoulder, elbow) as a Xacro model running in
Gazebo under `gazebo_ros_control` effort controllers. You type a pose name
— `home`, `pick` or `place` — and the arm moves there under fuzzy control.
A pose counts as reached only when the **measured** joint angles from
`/joint_states` are all within **0.02 rad** of the target, so success is
decided by real feedback, not by the command that was sent.

## What We Built

- **Robot model** — Xacro arm with three revolute joints, effort
  transmissions, collision cylinders and cylinder inertia.
- **Fuzzy controller** — 49-rule Mamdani engine (7 triangular sets:
  NB, NM, NS, ZE, PS, PM, PB) running per joint at 50 Hz, plus gravity
  compensation and velocity damping.
- **Real joint feedback** — the control loop and the success check both
  read `/joint_states`; if feedback is lost for over 5 s the request fails
  instead of reporting a false success.
- **Custom interfaces** — `MoveToPose.srv` for pose requests and
  `ArmStatus.msg` publishing measured angles and state.
- **Terminal commander** — type a pose name, get a success/failure reply;
  unknown poses are rejected without moving the arm.
- **One launch file** — Gazebo, the model, the controllers and the control
  node all start together.

## Screenshots

| Home | Pick | Place |
| :---: | :---: | :---: |
| <img src="docs/screenshots/home.svg" alt="Arm at home pose" width="100%"> | <img src="docs/screenshots/pick.svg" alt="Arm at pick pose" width="100%"> | <img src="docs/screenshots/place.svg" alt="Arm at place pose" width="100%"> |
| `home` — `[0.0, 0.0, 0.0]` | `pick` — `[0.6, 1.3, 1.4]` | `place` — `[-0.6, 1.1, 1.2]` |

**ROS node graph (`rqt_graph`, Nodes/Topics)**

<img src="docs/screenshots/rqt-graph.svg" alt="ROS node and topic graph" width="100%">

**Joint response, home → pick (recorded `/joint_states`)**

<img src="docs/screenshots/joint-response.svg" alt="Joint response curves" width="100%">

## System Architecture

<img src="docs/screenshots/architecture.svg" alt="System architecture block diagram" width="100%">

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

The commander calls the `/move_to_pose` service (`pose_name` in,
`success` + `message` out). The controller looks the pose up on the
Parameter Server (`/poses`, loaded from `poses.yaml`), validates it, then
repeatedly computes a fuzzy effort for each joint from the measured
`/joint_states` feedback and publishes `std_msgs/Float64` commands to the
effort controllers. `joint_state_controller` publishes the real joint
positions and velocities at 50 Hz, and the controller publishes measured
angles plus state (`idle`/`moving`) on `/arm_status`.

## Robot Model

A fixed `base_link` carries three moving links: `joint1` rotates about Z
(base), `joint2` and `joint3` about Y (shoulder, elbow). Link lengths are
0.30 / 0.25 / 0.20 m with masses 1.0 / 0.6 / 0.3 kg. Each link has detailed
visual shapes but one simple collision cylinder, keeping physics fast and
stable. Inertia uses the solid-cylinder formulas
`Ixx = Iyy = m(3r² + l²)/12` and `Izz = mr²/2`. Every joint has damping 0.5
and a `SimpleTransmission` on the effort interface, exposed to
`ros_control` by the `gazebo_ros_control` plugin.

| Joint | Parent → Child | Axis | Limits (rad) | Effort | Velocity |
| --- | --- | :---: | :---: | :---: | :---: |
| joint1 | base_link → link1 | Z | ±3.14 | 20 | 2.0 |
| joint2 | link1 → link2 | Y | ±2.35 | 20 | 2.0 |
| joint3 | link2 → link3 | Y | ±2.35 | 10 | 2.0 |

## Configuration and Interfaces

- **`config/poses.yaml`** — named target poses in radians: `home`
  `[0.0, 0.0, 0.0]`, `pick` `[0.6, 1.3, 1.4]`, `place` `[-0.6, 1.1, 1.2]`.
- **`config/fuzzy_config.yaml`** — per-joint scaling onto the fuzzy
  universe [-1, 1] (error bound 3.14/2.35 rad, error-rate bound
  15.0 rad/s, output bound 1.4), success tolerance 0.02 rad, 25 s timeout,
  velocity damping 0.02, and gravity-compensation parameters.
- **`msg/ArmStatus.msg`** — measured `j1, j2, j3` angles and `state`.
- **`srv/MoveToPose.srv`** — `string pose_name` → `bool success`,
  `string message`.

## Fuzzy Controller

Each joint is controlled independently by the same engine
(`scripts/fuzzy_core.py`, ROS-free and unit-tested). The inputs are
position error `e = target − measured` and error rate
`de = −measured velocity` — using measured velocity avoids the spikes that
differentiating the error each tick produced. Both inputs are clamped and
scaled onto [-1, 1]. Seven triangular membership functions (NB, NM, NS,
ZE, PS, PM, PB) are centred at -1, -2/3, -1/3, 0, 1/3, 2/3 and 1 with
half-width 1/3, for error, error rate and output alike — a 7×7 = 49-rule
base. Inference is Mamdani (min/max); defuzzification is the centroid
method, `u = Σ(strengthᵢ × centreᵢ) / Σ(strengthᵢ)`, scaled back by the
output bound. The rule logic follows the combined offset of error and
error rate, so a large error still brakes toward ZE when the joint is
already rushing back, which limits overshoot.

Membership functions for error, error rate and output:

| Error | Error Rate | Output |
| :---: | :---: | :---: |
| <img src="docs/screenshots/mf-error.svg" alt="Error membership functions" width="100%"> | <img src="docs/screenshots/mf-rate.svg" alt="Error rate membership functions" width="100%"> | <img src="docs/screenshots/mf-output.svg" alt="Output membership functions" width="100%"> |

Rule base (rows: error, columns: error rate, cells: output — NB/NS/ZE/PS/PB
subset of the implemented 49 rules):

| e \ de | NB | NS | ZE | PS | PB |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **NB** | NB | NB | NB | NM | ZE |
| **NS** | NB | NM | NS | ZE | PM |
| **ZE** | NB | NS | ZE | PS | PB |
| **PS** | NM | ZE | PS | PM | PB |
| **PB** | ZE | PM | PB | PB | PB |

The controller then adds gravity compensation for joint2/joint3, subtracts
velocity damping (`0.02 × velocity`), and clamps the final effort to the
joint limits (20, 20, 10). Tuning was done through the YAML scaling values
rather than the rules: the output bound was doubled during development
(0.7 → 1.4) because motion was too slow. Sample check: error = 1.0 rad,
error rate = 0 gives an effort of **0.5957** with joint2 scaling.

## Nodes and Launch

- **`arm_controller_node`** — service server for `/move_to_pose`. Rejects
  unknown names, malformed values and out-of-limit targets without moving,
  then runs a 50 Hz loop: read `/joint_states`, compute fuzzy effort +
  gravity compensation − damping, publish the three effort commands, and
  check whether fresh feedback (received after the request started) shows
  every joint within 0.02 rad. Fails clearly on the 25 s timeout or if
  feedback is lost for over 5 s, keeps holding the pose after success, and
  publishes `/arm_status` every 0.1 s.
- **`user_commander_node`** — separate terminal interface: waits for the
  service, lists pose names from `/poses`, validates input locally, calls
  the service and prints the reply, handling exceptions without crashing.
- **`launch/arm_simulation.launch`** — sets `robot_description` from the
  Xacro, loads the three YAML files, starts Gazebo with the world, starts
  `robot_state_publisher`, spawns the arm, spawns the joint-state and
  effort controllers, and starts the controller node — one command total.

Node flowcharts:

| `arm_controller_node` | `user_commander_node` |
| :---: | :---: |
| <img src="docs/screenshots/flow-controller.svg" alt="Controller node flowchart" width="100%"> | <img src="docs/screenshots/flow-commander.svg" alt="Commander node flowchart" width="100%"> |

## Real Joint Feedback

`joint_state_controller` publishes the real simulated joint positions and
velocities on `/joint_states` at 50 Hz. Measured positions close the fuzzy
loop, measured velocities provide the error-rate input and damping term,
and `/arm_status` reports measured angles rather than commanded ones.
Success is returned only when a feedback message received after the
request started shows all three joints within tolerance; if feedback stops
for more than 5 s the request fails with *"lost /joint_states feedback"*
instead of falsely reporting success — observed in practice when the
simulation was stopped while the commander kept running. Measured vs target comparison for the `pick` pose, from the recorded
`/joint_states` rosbag (home → pick):

<img src="docs/screenshots/measured-vs-target.svg" alt="Measured vs target joint angles" width="100%">

| Joint | Target (rad) | Measured (rad) | Error (rad) | Within 0.02 rad? |
| --- | ---: | ---: | ---: | :---: |
| Joint 1 | 0.600 | 0.595 | 0.0053 | ✅ |
| Joint 2 | 1.300 | 1.296 | 0.0042 | ✅ |
| Joint 3 | 1.400 | 1.397 | 0.0035 | ✅ |

Every joint error was below the 0.02 rad success tolerance, which is how
the controller decided the pose was reached — from measured feedback, not
from the commanded values.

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

ROS 1 Noetic on Ubuntu 20.04. This repository is the ROS package itself, so
clone it inside the catkin workspace `src` folder:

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
| Lost joint feedback | Stop simulation, request pose | Lost-feedback failure | ✅ Pass |

Home → pick performance, measured from a recorded `/joint_states` rosbag:

| Joint | Rise Time (s) | Settling Time (s) | Overshoot (%) | Steady-State Error (rad) |
| --- | ---: | ---: | ---: | ---: |
| Joint 1 | 3.00 | 4.56 | 0.0 | 0.0053 |
| Joint 2 | 1.98 | 3.74 | 0.0 | 0.0042 |
| Joint 3 | 2.28 | 4.06 | 0.0 | 0.0035 |

All three joints reached the target with no overshoot and steady-state
error below 0.006 rad — well inside the 0.02 rad success tolerance.

## Problems, Limitations and Conclusion

- **Missing ROS packages** made the build/launch fail with "Resource not
  found" errors; solved by installing the `ros-noetic-*` packages and
  sourcing `/opt/ros/noetic/setup.bash` before building.
- **Uneven speed between poses** — returning home is faster than moving to
  pick/place because gravity compensation assists motion toward upright
  and opposes motion away from it; left as a per-joint tuning item rather
  than changed untested.
- **Duplicate launch errors and lag** occurred when an old Gazebo was
  still running; solved by stopping it and running exactly one launch.

The project achieved its objectives: a 3-DOF Xacro arm with effort
transmissions, a 49-rule fuzzy controller with gravity compensation,
custom interfaces, controller and commander nodes, one-command launch, and
real joint feedback deciding success within 0.02 rad. Limitations: joints
are controlled independently (no trajectory planning, so paths are not
straight lines in task space), speed is uneven between poses, and
performance was measured for one home-to-pick motion. Natural next steps:
measure every pose, tune gravity/output scaling per joint for uniform
speed, and add smooth trajectory interpolation between poses.

## License

[MIT](LICENSE)
