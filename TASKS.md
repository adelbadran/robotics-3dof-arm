# Task division — 5 members, equal shares

Rule: each member owns one module end-to-end (build + test + report
section). Shares are balanced by effort, not by lines of code.
Adel leads and integrates, with a module share equal to the others.

## Adel — Lead & final integration (last touch on everything)

- Reviews every pull request; final word on merges
- Integrates all modules into the running system
- Final tuning pass on the assembled system (controller, poses, demo)
- Final report assembly and demo run
- Report section: system integration

## Abdelrahman — Robot model & Gazebo world

- URDF/Xacro model of the 3-DOF arm (links, joints, limits, inertials)
- Gazebo world: ground, lighting, target objects
- Joint controllers configuration (ros_control YAML)
- Report section: robot model and simulation setup

## Kenzy — Kinematics

- Forward kinematics and workspace analysis
- Inverse kinematics (analytic, with singularity handling)
- Kinematics verification against Gazebo joint states
- Report section: kinematics

## Yasmin — Trajectory & commander interface

- Trajectory generation between poses (smooth joint profiles)
- Commander interface: send pose goals, read arm status feedback
- Pose library (YAML) for demo scenarios
- Report section: trajectory planning and interface

## Mena — Fuzzy control

- Fuzzy controller: membership functions, rule base, defuzzification
- Controller tuning on real joint errors from Gazebo
- Controller verification against target poses
- Report section: control approach

## Shared (everyone)

- Environment setup on own machine (docs/SETUP.md)
- Testing: each member tests their own module and records results
  (screenshots, plots, error measurements) for the report
- Weekly checkpoint: each member demos their module progress
- Code review: review at least one pull request per week

## Milestones

1. Environment ready + repo cloned and built by everyone
2. Arm model loads in Gazebo, joints move under controller config
3. Kinematics verified; commander sends goals and reads feedback
4. Fuzzy controller drives joints to target poses
5. Full demo scenario runs end-to-end; report and slides ready
