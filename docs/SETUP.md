# Environment setup

Goal: every team member runs the same simulation. Do these steps once,
then verify with the checklist at the end.

## 1. ROS + Gazebo

- Ubuntu 20.04 with ROS Noetic (recommended, matches course labs),
  or the ROS distro your lab machine already runs — record your distro
  in the team Notion page so mismatches are visible early.
- Gazebo comes with the ROS desktop-full install:
  `sudo apt install ros-noetic-desktop-full`
- Create the catkin workspace:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws && catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. Clone and build

```bash
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git
cd ~/catkin_ws && catkin_make
source devel/setup.bash
```

## 3. Python dependencies (fuzzy controller)

```bash
pip install -r ~/catkin_ws/src/robotics-3dof-arm/requirements.txt
```

## 4. Verify your environment

- [ ] `roscore` starts without errors
- [ ] `gazebo` opens and loads an empty world
- [ ] `catkin_make` builds the workspace with no errors
- [ ] `python3 -c "import skfuzzy"` runs without errors

If any step fails, write the exact error in the team Notion page
under "Environment issues" and pair with a member whose setup works.

## 5. Git workflow

```bash
git checkout -b feature/<your-name>-<short-topic>
# work, commit in small steps
git push -u origin feature/<your-name>-<short-topic>
```

Open a pull request to `main`, ask one teammate to review, merge
after approval. Pull `main` before starting new work.
