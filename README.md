# `my_robot_nav`

ROS 2 Jazzy + Gazebo Sim 8 (Harmonic) package for `my_robot` with autonomous navigation (**SLAM + Nav2**) and **Windows webcam hand gesture control** piped directly into WSL2:

- **URDF/Xacro** (`urdf/my_robot.urdf.xacro`): differential-drive chassis, wheels, rear caster, and 360° 2D `gpu_lidar` (`/scan`)
- **`ros2_control`** (`gz_ros2_control/GazeboSimSystem`): `joint_state_broadcaster` and `diff_drive_controller`
- **`slam_toolbox`**: online async SLAM mapping (`config/mapper_params_online_async.yaml`)
- **`nav2_bringup`**: autonomous navigation (`config/nav2_params.yaml`), supporting both live SLAM mode and saved-map AMCL mode
- **Hand gesture control** (`hand_gesture_windows/gesture_gazebo_control.py` → `scripts/gesture_bridge.py`): OpenCV + MediaPipe Tasks API on Windows piped directly over `stdin` into WSL2 (no IP, port, or firewall config needed)
- **Legacy compatibility** (`scripts/twist_to_stamped.py`): relays `/cmd_vel_unstamped` (`Twist`) → `/cmd_vel` (`TwistStamped`)

## Folder Structure

```text
my_robot_nav/
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── controllers.yaml
│   ├── gz_bridge.yaml
│   ├── mapper_params_online_async.yaml
│   ├── nav2_params.yaml
│   └── view_robot.rviz
├── launch/
│   ├── sim.launch.py          # Gazebo + ros2_control + bridge + twist_to_stamped
│   ├── slam.launch.py         # slam_toolbox + RViz2
│   └── nav2.launch.py         # Nav2 (live SLAM or saved-map AMCL mode)
├── scripts/
│   ├── gesture_bridge.py      # WSL2 ROS 2 node: stdin -> /cmd_vel or Nav2 goals
│   └── twist_to_stamped.py    # /cmd_vel_unstamped (Twist) -> /cmd_vel (TwistStamped)
├── urdf/
│   └── my_robot.urdf.xacro
├── worlds/
│   └── my_robot_room.sdf
└── hand_gesture_windows/
    └── gesture_gazebo_control.py   # Windows OpenCV + MediaPipe hand gesture sender
```

---

## 1. Prerequisites

- **WSL2 (`Ubuntu-24.04`)** with WSLg (or native Ubuntu 24.04 for simulation/Nav2)
- **ROS 2 Jazzy** and **Gazebo Sim 8 (Harmonic)**
- **Windows Python 3.13** with webcam access (for hand gesture control)

---

## 2. Install ROS 2 Dependencies (WSL2 / Ubuntu 24.04)

```bash
sudo apt update
sudo apt install -y \
  git \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-xacro \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-diff-drive-controller \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-msgs \
  ros-jazzy-rviz2 \
  ros-jazzy-teleop-twist-keyboard
```

---

## 3. Clone & Build Workspace (WSL2)

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Chandragupt07/-my_robot_nav_ros.git my_robot_nav
```

Fix line endings (if cloned on Windows) and mark ROS 2 scripts executable:

```bash
sed -i 's/\r$//' ~/ros2_ws/src/my_robot_nav/scripts/*.py
chmod +x ~/ros2_ws/src/my_robot_nav/scripts/*.py
```

Build the workspace:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # optional verification
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

*(On Windows, if you prefer keeping one local clone and symlinking into WSL2: `ln -sfn /mnt/c/Users/<YOUR_USER>/my-robot-nav ~/ros2_ws/src/my_robot_nav`.)*

---

## 4. Run: Live SLAM + Nav2 (WSL2)

### Terminal 1 — Gazebo + `ros2_control` + Bridge
```bash
source ~/ros2_ws/install/setup.bash
GALLIUM_DRIVER=d3d12 ros2 launch my_robot_nav sim.launch.py
```
- Optional flags: `headless:=true` (runs Gazebo server without GUI to save CPU while RViz2 still visualizes everything), `world:=/path/to/world.sdf`.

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

Use **2D Goal Pose** in RViz2 to send navigation goals.

---

## 5. Hand Gesture Control (Windows → WSL2)

### One-Time Windows Setup (PowerShell)

1. Install Python packages:
   ```powershell
   py -3.13 -m pip install opencv-python mediapipe
   ```
2. Download the MediaPipe hand landmarker model **`hand_landmarker.task`** and place it inside `hand_gesture_windows\` (or your Windows home folder `C:\Users\<YOUR_USER>\`):
   - https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task

### Mode A — Direct Drive (`--mode drive`)

Publishes `TwistStamped` to `/cmd_vel` (with a 0.7 s safety watchdog).

1. Start **WSL2 Terminal 1** (`sim.launch.py`).
2. Run in **Windows PowerShell** (from inside the repo folder, or pass the full path):
   ```powershell
   py -3.13 hand_gesture_windows\gesture_gazebo_control.py --mode drive
   ```

| Fingers Open (Thumb ignored) | Command | Robot Action |
|---|---|---|
| **4** (Open hand) | `F` | Forward |
| **3** (Index + Middle + Ring) | `B` | Backward |
| **2** (Index + Middle) | `R` | Turn Right |
| **1** (Index only) | `L` | Turn Left |
| **0** (Fist) / No hand | `S` | Stop |
| **`q`** | — | Quit (auto-stop) |

### Mode B — Autonomous Nav2 Waypoints (`--mode nav2`)

Sends `NavigateToPose` goals to `/navigate_to_pose` (hold gesture for **0.6 s** to trigger).

1. Start **WSL2 Terminals 1, 2, and 3** (`sim.launch.py`, `slam.launch.py`, and `nav2.launch.py` — or skip `slam.launch.py` when using a saved map).
2. Run in **Windows PowerShell**:
   ```powershell
   py -3.13 hand_gesture_windows\gesture_gazebo_control.py --mode nav2
   ```

| Fingers Open (Thumb ignored) | Command | Nav2 Action |
|---|---|---|
| **4** (Open hand) | `F` | Home `(0.0, 0.0)` |
| **3** (Index + Middle + Ring) | `B` | Zone C — SE `(4.5, -4.0)` |
| **2** (Index + Middle) | `R` | Zone B — East `(5.2, 0.0)` |
| **1** (Index only) | `L` | Zone A — NW `(-4.0, 0.5)` |
| **0** (Fist) | `S` | Cancel active goal |
| No hand | `N` | Keep navigating |
| **`q`** | — | Quit |

> **Note:** Running `gesture_gazebo_control.py` without `--mode` defaults to `drive`. Passing `--mode` with no value causes an argparse error (`expected one argument`).

---

## 6. Manual Keyboard Control (Alternative)

Because ROS 2 Jazzy `diff_drive_controller` expects `TwistStamped` on `/cmd_vel`, remap unstamped teleop nodes to `/cmd_vel_unstamped` (relayed by `twist_to_stamped.py`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cmd_vel_unstamped
```

---

## 7. Save Map & Run with AMCL (Saved-Map Mode)

While SLAM is running:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/my_map
```

To navigate using the saved map later (with Terminal 1 `sim.launch.py` running — **do not** run `slam.launch.py`):
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot_nav nav2.launch.py map:=$HOME/ros2_ws/my_map.yaml use_rviz:=true
```

Set **2D Pose Estimate** in RViz2 if needed, then send **2D Goal Pose** (or use `--mode nav2` hand gestures).

---

## 8. Troubleshooting

- **Gazebo / RViz freezes in WSLg:** Replace `GALLIUM_DRIVER=d3d12` with `LIBGL_ALWAYS_SOFTWARE=1`.
- **Robot doesn't move on `/cmd_vel`:** ROS 2 Jazzy `diff_drive_controller` requires `geometry_msgs/msg/TwistStamped`. Check active topics and controllers:
  ```bash
  ros2 control list_controllers
  ros2 topic info -v /cmd_vel
  ros2 topic hz /scan
  ```
- **WSL distro name mismatch:** Edit `WSL_DISTRO = "Ubuntu-24.04"` in `hand_gesture_windows/gesture_gazebo_control.py` to match your distro from `wsl -l -v`.
- **Line ending (`\r`) error in WSL:**
  ```bash
  sed -i 's/\r$//' ~/ros2_ws/src/my_robot_nav/scripts/*.py
  chmod +x ~/ros2_ws/src/my_robot_nav/scripts/*.py
  ```
- **`oneDNN custom operations` warning on Windows:** Harmless TensorFlow/MediaPipe info message; safe to ignore.
- **Nav2 goal rejected / server not available:** Wait until `nav2.launch.py` finishes activating all lifecycle nodes before showing a gesture.
