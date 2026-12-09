# Robotics 3-DOF Arm

A 3-DOF robotic arm simulated in Gazebo and controlled with a
fuzzy-logic controller, built on ROS.

The arm has three revolute joints (base, shoulder, elbow). A
commander sends target poses, inverse kinematics converts them to
joint angles, and a fuzzy controller drives each joint to its
target while the arm state is published back for monitoring.

## Stack

- ROS (catkin) — nodes, messages, services
- Gazebo — physics simulation and visualization
- Python — controller, commander, fuzzy logic
- scikit-fuzzy — fuzzy inference

## Documentation

- [Setup guide](docs/SETUP.md) — build the project from scratch,
  step by step
- [Task division](TASKS.md) — module ownership

## Project layout (target structure)

```
robotics_3dof_arm/
├── package.xml
├── CMakeLists.txt
├── msg/ArmStatus.msg
├── srv/MoveToPose.srv
├── scripts/
│   ├── arm_controller_node.py
│   ├── user_commander_node.py
│   └── fuzzy_core.py
├── config/
│   ├── controllers.yaml
│   ├── fuzzy_config.yaml
│   └── poses.yaml
├── launch/arm_simulation.launch
├── worlds/arm_world.world
├── src/
└── tests/
```

## Contributing

Work on a branch named `feature/<name>-<topic>`, commit in small
steps, and open a pull request to `main`. One review minimum
before merging.
