# Task division

Module ownership is decided by team poll. The five modules:

## Fuzzy control & integration

Fuzzy controller (membership functions, rule base,
defuzzification), tuning on real joint errors, system integration
and final demo run.

## Robot model & Gazebo world

URDF/Xacro model of the 3-DOF arm, Gazebo world, ros_control
joint controller configuration.

## Kinematics

Forward kinematics, workspace analysis, inverse kinematics with
singularity handling, verification against Gazebo joint states.

## Trajectory & commander interface

Trajectory generation between poses, commander node (send goals,
read arm status), demo pose library.

## Testing, report & demo

Test plan and cases for every module, results (screenshots,
plots, error measurements), final report and presentation.

## Shared

- Each member builds their module end-to-end: code, test, and
  the report section for it.
- Weekly checkpoint: everyone demos progress.
- Code review: at least one pull request reviewed per week each.
