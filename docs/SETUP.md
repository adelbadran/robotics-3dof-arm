# Environment setup (Linux VM)

The team VMs already have ROS + Gazebo ready. You only need the
project itself: clone, install the Python dependencies, build.

## 1. Quick check (30 seconds)

```bash
roscore
# second terminal:
gazebo
# third terminal:
python3 -c "import skfuzzy; print('fuzzy ok')"
```

If all three run, skip to step 2. If something fails, see
"Fresh install" at the bottom.

## 2. Clone the project

```bash
git --version || sudo apt install -y git
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git
```

## 3. Dependencies

```bash
pip3 install -r ~/catkin_ws/src/robotics-3dof-arm/requirements.txt
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
```

## 4. Build

```bash
cd ~/catkin_ws && catkin_make
source devel/setup.bash
```

Build must finish with no errors. Record your ROS distro in the
team Notion page (Environment status table).

## VM notes

- 3D acceleration enabled in VM display settings (Gazebo needs it)
- Gazebo opens black or crashes: `export LIBGL_ALWAYS_SOFTWARE=1`
- RAM 4 GB minimum, 8 GB recommended

---

## Fresh install (only if ROS is missing)

Ubuntu 20.04 + ROS Noetic:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install -y ros-noetic-desktop-full python3-rosdep python3-pip build-essential
sudo rosdep init && rosdep update
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc && source ~/.bashrc
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws && catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

Then continue from step 2 above.
