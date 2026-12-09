# Robotics Final Project — 3-DOF Robotic Arm

Simulation of a 3-DOF robotic arm in Gazebo with a fuzzy-logic
controller, built with ROS. Faculty of AI, Menofia University —
Intelligent Systems, Level 4.

## Team

| Member | Role |
| --- | --- |
| Adel | Team lead — final integration & review (last touch) |
| Abdelrahman | Robot model (URDF) & Gazebo world |
| Kenzy | Kinematics (forward / inverse) |
| Yasmin | Trajectory planning & commander interface |
| Mena | Fuzzy control |

Task division and weekly plan: see [TASKS.md](TASKS.md).

## Repository layout

```
src/        ROS package source (nodes, messages, services) — team writes the code
config/     Controller and pose configuration (YAML)
launch/     ROS launch files
worlds/     Gazebo world files
tests/      Test scripts and test notes
docs/       Setup guide, report material, screenshots
```

## Getting started

1. Follow [docs/SETUP.md](docs/SETUP.md) to prepare ROS + Gazebo and
   the Python dependencies.
2. Clone this repo into your catkin workspace `src/`.
3. Build with `catkin_make`, source the workspace, launch the
   simulation (launch file name will be added by the team).
4. Pick your task from [TASKS.md](TASKS.md), work on a branch named
   `feature/<your-name>-<short-topic>`, and open a pull request.

## Working rules

- No direct pushes to `main` — pull requests only, one reviewer minimum.
- Every module owner writes the report section for their module.
- Commit messages: short and clear, e.g. `fuzzy: tune error membership ranges`.
