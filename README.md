# Fuzzy-Logic Control of a 3-DOF Robotic Arm in ROS and Gazebo

A three-degree-of-freedom (3-DOF) robotic arm simulated in ROS Noetic
and Gazebo, controlled by a Mamdani fuzzy-logic controller with gravity
compensation and real joint feedback.

## Abstract

The arm model is defined in Xacro with three revolute joints (base,
shoulder and elbow), effort transmissions and the `gazebo_ros_control`
plugin. A Python fuzzy-logic controller uses joint position error and
error rate as inputs and produces an effort command for each joint,
with gravity compensation and velocity damping. Named poses (`home`,
`pick` and `place`) are stored on the ROS Parameter Server and
requested through a custom `/move_to_pose` service. Real joint
feedback from `/joint_states` is used both for closed-loop control and
for deciding success: a pose is reported as reached only after fresh
feedback shows every joint within 0.02 rad of its target.

## 1. Introduction

Controlling a robot arm joint is a nonlinear problem: gravity load
changes with posture, links are coupled, and a controller that is well
tuned in one pose can be sluggish or oscillatory in another. Fuzzy
logic suits this task because expert rules of the form "if the error
is large and the joint is not already rushing back, push hard; if the
error is small, push gently" can be encoded directly without an exact
dynamic model.

Objectives:

- Build a 3-DOF arm model in Xacro
- Implement a fuzzy controller with a custom message and service
- Provide two ROS nodes (controller and commander)
- Start the whole simulation with one launch command
- Add real joint feedback as the additional feature

## 2. System Overview

The user runs `user_commander_node` in a terminal and types a pose
name. The commander calls the `/move_to_pose` service
(`MoveToPose.srv`: `pose_name` in, `success` and `message` out).
`arm_controller_node` looks the pose up on the Parameter Server
(`/poses`, loaded from `poses.yaml`), validates it, then repeatedly
computes a fuzzy effort for each joint from the measured
`/joint_states` feedback and publishes `std_msgs/Float64` commands to
`/jointX_effort_controller/command`. The effort controllers
(ros_control) drive the Gazebo model through the `gazebo_ros_control`
plugin, while `joint_state_controller` publishes the real joint
positions and velocities on `/joint_states` at 50 Hz. The controller
also publishes the measured angles and its state (idle/moving) on
`/arm_status` (`ArmStatus.msg`).

| File | Purpose |
| --- | --- |
| `urdf/arm_3dof.xacro` | Robot model |
| `config/fuzzy_config.yaml` | Fuzzy scaling, tolerance, gravity parameters |
| `config/poses.yaml` | Named poses |
| `config/controllers.yaml` | ros_control controllers |
| `msg/ArmStatus.msg` | Custom status message |
| `srv/MoveToPose.srv` | Custom pose service |
| `scripts/fuzzy_core.py` | ROS-free fuzzy engine |
| `scripts/arm_controller_node.py` | Service server and control loop |
| `scripts/user_commander_node.py` | Terminal interface |
| `launch/arm_simulation.launch` | One-command start-up |
| `worlds/arm_world.world` | Gazebo world |

## 3. Robot Model

The model consists of a fixed `base_link` anchored to the world and
three moving links. `joint1` rotates `link1` about the vertical Z axis
(base rotation), `joint2` rotates `link2` about Y (shoulder) and
`joint3` rotates `link3` about Y (elbow). Link lengths are 0.30 m,
0.25 m and 0.20 m, with masses 1.0, 0.6 and 0.3 kg; the base is
0.10 m high and 2.0 kg. Each link has detailed visual shapes but a
single simple cylinder for collision, which keeps physics fast and
stable. Inertial properties use the solid-cylinder formulas about the
link centre: `Ixx = Iyy = m(3r² + l²)/12` and `Izz = mr²/2`. Every
joint has damping 0.5 and a `SimpleTransmission` with
`hardware_interface/EffortJointInterface`. The `gazebo_ros_control`
plugin exposes these effort interfaces to ros_control.

| Joint | Parent → Child | Axis | Lower (rad) | Upper (rad) | Effort | Velocity |
| --- | --- | --- | --- | --- | --- | --- |
| joint1 | base_link → link1 | 0 0 1 (Z) | -3.14 | 3.14 | 20 | 2.0 |
| joint2 | link1 → link2 | 0 1 0 (Y) | -2.35 | 2.35 | 20 | 2.0 |
| joint3 | link2 → link3 | 0 1 0 (Y) | -2.35 | 2.35 | 10 | 2.0 |

## 4. Configuration Files, Message and Service

`fuzzy_config.yaml` stores, per joint, the scaling bounds that map
real values onto the scaled fuzzy universe [-1, 1]: error `real_max`
3.14 rad for joint1 and 2.35 rad for joint2/joint3, error-rate
`real_max` 15.0 rad/s, and output `real_max` 1.4 (effort units), all
with `scaled_max` 1.0. It also stores the success tolerance
(0.02 rad), the motion timeout (25 s), velocity damping (0.02 per
joint) and the gravity-compensation parameters.

`poses.yaml` stores named target poses as `[joint1, joint2, joint3]`
in radians:

| Pose | Joint 1 (rad) | Joint 2 (rad) | Joint 3 (rad) |
| --- | --- | --- | --- |
| home | 0.0 | 0.0 | 0.0 |
| pick | 0.6 | 1.3 | 1.4 |
| place | -0.6 | 1.1 | 1.2 |

`ArmStatus.msg` contains `float64 j1, j2, j3` (measured joint angles)
and `string state`. `MoveToPose.srv` takes `string pose_name` and
returns `bool success` and `string message`.

## 5. Fuzzy Logic Controller

Each joint is controlled independently by the same fuzzy engine
(`scripts/fuzzy_core.py`). The inputs are position error
`e = target − measured angle` and error rate
`de = −measured joint velocity`. Both inputs are clamped and scaled
onto [-1, 1] using the bounds in `fuzzy_config.yaml`. Seven
triangular membership functions — NB, NM, NS, ZE, PS, PM, PB — are
centred at -1, -2/3, -1/3, 0, 1/3, 2/3 and 1, each with half-width
1/3, for error, error rate and output alike, giving a 7×7 (49-rule)
base. Inference is Mamdani: a rule fires with strength
`min(μe, μde)`, and strengths for the same output term are combined
with `max`. Defuzzification is the centroid (height) method over
output centres, `u = Σ(strengthᵢ × centreᵢ) / Σ(strengthᵢ)`, then
scaled back by output `real_max` (1.4). The controller adds gravity
compensation for joint2/joint3, subtracts velocity damping
(0.02 × velocity), and clamps the final effort to the joint effort
limits (20, 20, 10).

Sample check: error = 1.0 rad, error rate = 0, joint2 scaling gives a
positive effort of 0.5957.

## 6. ROS Nodes and Launch File

`arm_controller_node` is the service server for `/move_to_pose`. On a
request it reads the pose from the Parameter Server, rejects unknown
names, malformed values and targets outside the joint limits without
moving, then runs a 50 Hz loop: read the latest `/joint_states`,
compute fuzzy effort + gravity compensation − damping for each joint,
publish the three effort commands, and check whether fresh feedback
shows every joint within 0.02 rad of target. It fails with a clear
message on timeout (25 s) or if `/joint_states` feedback is lost for
more than 5 s. After success it keeps holding the pose with the same
control law, and publishes measured angles plus state (idle/moving)
on `/arm_status` every 0.1 s.

`user_commander_node` runs separately in its own terminal: it waits
for the service, lists pose names from the `/poses` parameter, reads
a name, validates it locally, calls the service and prints the
success/failure reply.

The launch file, in order: sets `robot_description` by running xacro
on `arm_3dof.xacro`; loads `fuzzy_config.yaml`, `poses.yaml` and
`controllers.yaml` onto the Parameter Server; starts Gazebo with
`worlds/arm_world.world`; starts `robot_state_publisher`; spawns the
arm model; spawns `joint_state_controller` and the three effort
controllers; and starts `arm_controller_node`.

## 7. Additional Feature: Real Joint Feedback

Real joint feedback is implemented through `/joint_states`.
`joint_state_controller` publishes the real (simulated) joint
positions and velocities at 50 Hz, and `arm_controller_node`
subscribes to it: measured positions close the fuzzy loop, measured
velocities provide the error-rate input and damping term, and
`/arm_status` reports the measured angles rather than the commanded
ones. Success is returned only when a `/joint_states` message
received after the request started shows all three joints within the
0.02 rad tolerance of their targets. If feedback stops for more than
5 s the request fails with "lost /joint_states feedback" instead of
falsely reporting success.

## 8. Results and Testing

| ID | Test | Input | Expected | Observed | Result |
| --- | --- | --- | --- | --- | --- |
| T1 | Move to home | home | Reaches home | Success | Pass |
| T2 | Move to pick | pick | Reaches pick | Success | Pass |
| T3 | Move to place | place | Reaches place | Success | Pass |
| T4 | Invalid pose | unknown | Rejected | "Unknown pose", arm did not move | Pass |
| T5 | Lost joint feedback | Stop simulation, then request pose | Failure message | Lost `/joint_states` feedback | Pass |

Controller performance for the home-to-pick motion, measured from a
recorded `/joint_states` rosbag:

| Joint | Rise Time (s) | Settling Time (s) | Overshoot (%) | Steady-State Error (rad) |
| --- | --- | --- | --- | --- |
| Joint 1 | 3.00 | 4.56 | 0.0 | 0.0053 |
| Joint 2 | 1.98 | 3.74 | 0.0 | 0.0042 |
| Joint 3 | 2.28 | 4.06 | 0.0 | 0.0035 |

All three joints reached the pick target with no overshoot and
steady-state error below 0.006 rad.

## 9. Problems and Conclusion

- Missing ROS packages on the VM made the build/launch fail with
  "Resource not found" errors; solved by installing the `ros-noetic-*`
  packages and sourcing `/opt/ros/noetic/setup.bash` before building.
- Uneven speed between poses: returning home was faster than moving
  to pick/place because gravity compensation assists motion toward
  upright and opposes motion away from it.
- Duplicate "already exists" controller errors and command lag
  occurred when an old launch/Gazebo was still running in the
  background; solved by stopping the old launch and running exactly
  one launch instance.

The project achieved its objectives: a 3-DOF Xacro arm model with
effort transmissions, a 49-rule fuzzy controller with gravity
compensation, custom `ArmStatus`/`MoveToPose` interfaces, controller
and commander nodes, one-command launch, and real joint feedback
deciding success within 0.02 rad. Limitations: joints are controlled
independently (no full dynamic coupling or trajectory planning),
speed is uneven between poses because of the gravity term, and
performance was measured for one home-to-pick motion only.

## How to Run

Stack: ROS 1 Noetic on Ubuntu 20.04 (catkin), Gazebo with
`gazebo_ros_control` effort controllers, Python.

The repository is the ROS package itself. Clone it inside the catkin
workspace `src` folder:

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

Type a pose name (`home`, `pick` or `place`), or `quit`.

## Project Files

- Source code: https://github.com/adelbadran/robotics-3dof-arm
- Full project files (video, screenshots, report): https://drive.google.com/drive/folders/1YwF0JkM-hXEh5KwRgqjproNZZcJbahkZ
