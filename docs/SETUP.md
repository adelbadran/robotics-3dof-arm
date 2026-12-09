# Environment setup (Linux VM)

The whole team works on Linux virtual machines. Run these commands
once, in order, on your VM.

## VM settings first

- RAM: 4 GB minimum, 8 GB recommended
- CPUs: 2 minimum, 4 recommended
- Enable 3D acceleration in the VM display settings (Gazebo needs it)
- If Gazebo opens black or crashes, use software rendering:
  `export LIBGL_ALWAYS_SOFTWARE=1`

## 1. ROS Noetic + Gazebo (Ubuntu 20.04)

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release

sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -

sudo apt update
sudo apt install -y ros-noetic-desktop-full
sudo apt install -y python3-rosdep python3-rosinstall python3-rosinstall-generator python3-wstool build-essential

sudo rosdep init
rosdep update

echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. Catkin workspace

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws && catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 3. Clone the project and install dependencies

```bash
cd ~/catkin_ws/src
git clone https://github.com/adelbadran/robotics-3dof-arm.git

sudo apt install -y python3-pip
pip3 install -r ~/catkin_ws/src/robotics-3dof-arm/requirements.txt

cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
```

## 4. Build

```bash
cd ~/catkin_ws && catkin_make
source devel/setup.bash
```

## 5. Verify

```bash
roscore
# in a second terminal:
gazebo
# in a third terminal:
python3 -c "import skfuzzy; print('fuzzy ok')"
```

All three must run without errors. If something fails, paste the
exact error in the team Notion page under "Environment issues".
