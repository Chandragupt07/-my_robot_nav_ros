# `my_robot_nav`

ROS 2 Jazzy + Gazebo Sim 8 (Harmonic) package for `my_robot`:
- **URDF/Xacro** (`urdf/my_robot.urdf.xacro`) with differential drive chassis, wheels, rear caster, and 360° 2D `gpu_lidar` (`/scan`)
- **`ros2_control`** (`gz_ros2_control/GazeboSimSystem`) with `joint_state_broadcaster` and `diff_drive_controller`
- **`slam_toolbox`** online async SLAM mapping (`config/mapper_params_online_async.yaml`)
- **`nav2_bringup`** autonomous navigation (`config/nav2_params.yaml`), supporting both live SLAM mode and saved-map AMCL mode
- **Legacy compatibility**: `scripts/twist_to_stamped.py` relays `/cmd_vel_unstamped` (`Twist`) → `/cmd_vel` (`TwistStamped`)

## Extra Dependencies (WSL2 Ubuntu 24.04 / ROS 2 Jazzy)

Make sure Gazebo `ros2_control` and `xacro` are also installed:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-xacro \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-bringup \
  ros-jazzy-rviz2
```

## Build Workspace (WSL2)

```bash
mkdir -p ~/ros2_ws/src
ln -sfn /mnt/c/Users/chandragupt/ros2-gazebo-gesture-robot/my_robot_nav ~/ros2_ws/src/my_robot_nav
cd ~/ros2_ws
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

*(Prefer copying instead of symlink? Replace `ln -sfn ...` with `cp -r /mnt/c/Users/chandragupt/ros2-gazebo-gesture-robot/my_robot_nav ~/ros2_ws/src/`.)*

## Run: Live SLAM + Nav2

### Terminal 1 — Gazebo + `ros2_control` + Bridge
```bash
source ~/ros2_ws/install/setup.bash
GALLIUM_DRIVER=d3d12 ros2 launch my_robot_nav sim.launch.py
```

### Terminal 2 — SLAM Toolbox + RViz2
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot_nav slam.launch.py
```

### Terminal 3 — Nav2 Navigation
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot_nav nav2.launch.py
```

Now use **2D Goal Pose** in RViz2 to send navigation goals, or drive manually using:
```bash
# Legacy keyboard script (unstamped Twist -> relay)
python3 ~/ros2_ws/drive_keys.py --ros-args -r /cmd_vel:=/cmd_vel_unstamped
```

### Save Map (optional)
```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/my_map
```

### Run with Saved Map (AMCL mode)
With Terminal 1 (`sim.launch.py`) running, launch Nav2 with the saved map (do not run `slam.launch.py` at the same time):
```bash
ros2 launch my_robot_nav nav2.launch.py map:=$HOME/ros2_ws/my_map.yaml use_rviz:=true
```

## Troubleshooting

- **Gazebo / RViz freezes in WSLg:** Replace `GALLIUM_DRIVER=d3d12` with `LIBGL_ALWAYS_SOFTWARE=1`.
- **Robot doesn't move on `/cmd_vel`:** ROS 2 Jazzy `diff_drive_controller` expects `geometry_msgs/msg/TwistStamped` on `/cmd_vel`. Check active topics with `ros2 topic info -v /cmd_vel` and `ros2 control list_controllers`.
- **Note on line endings:** If `twist_to_stamped.py` fails to run with `\r` error in WSL, run:
  ```bash
  sed -i 's/\r$//' ~/ros2_ws/src/my_robot_nav/scripts/twist_to_stamped.py
  chmod +x ~/ros2_ws/src/my_robot_nav/scripts/twist_to_stamped.py
  ```
