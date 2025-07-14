```bash
sudo apt install ros-humble-ur
sudo apt install ros-humble-gazebo-ros2-control
```

```bash
cd ~/ros2_ws/src
git clone -b humble https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver.git
vcs import < Universal_Robots_ROS2_Driver/ur.ros2.repos
rosdep install --from-paths . --ignore-src -r -y
```

```
colcon build --symlink-install
source install/setup.bash
```

```bash
ros2 launch ur_gazebo ur5e.launch.py
```