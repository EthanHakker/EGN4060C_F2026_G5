# Gazebo Simulation | Robotic Search in Hazardous Environments

This directory contains the ROS 2 and Gazebo simulation environment for our EGN4060C Introduction to Robotics project at the University of Central Florida.

The project focuses on developing a multi-robot search-and-rescue system capable of navigating hazardous environments, detecting potential victims, and supporting autonomous exploration.

## 1. Software Requirements

- Ubuntu 24.04 (native or WSL2)
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3
- `colcon`
- `xacro`
- `ros_gz_sim`
- `ros_gz_bridge`
- `robot_state_publisher`

Ensure ROS 2 Jazzy and Gazebo Harmonic are installed and configured before proceeding.

## 2. Repository Structure

```text
gazebo/
├── README.md
├── custom_msg_ws/
└── hsr_description/
    ├── config/
    │   ├── ros_gz_bridge_multi.yaml
    │   └── ...
    ├── launch/
    │   ├── sim.launch.py
    │   ├── multi_robot.launch.py
    │   └── ...
    ├── urdf/
    │   ├── hsr_multi.urdf.xacro
    │   ├── hsr_multi.gazebo.xacro
    │   └── ...
    ├── worlds/
    ├── meshes/
    ├── scripts/
    └── docs/
```

The original single-robot simulation is preserved. Multi-robot functionality is implemented in separate files.

## 3. Workspace Setup

Clone the repository:

```bash
git clone https://github.com/EthanHakker/EGN4060C_F2026_G5.git
```

Create a ROS 2 workspace and copy the simulation package:

```bash
mkdir -p ~/hsr_ws/src
cp -r ~/EGN4060C_F2026_G5/gazebo/hsr_description ~/hsr_ws/src/
```

Build the workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/hsr_ws
colcon build --symlink-install
source install/setup.bash
```

Source the workspace in every new terminal before running ROS 2 commands:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

## 4. Single-Robot Simulation

To launch the original single-robot simulation:

```bash
ros2 launch hsr_description sim.launch.py
```

This launches the original HSR robot in Gazebo.

The original simulation is retained for compatibility with existing development and testing.

## 5. Multi-Robot Simulation

The multi-robot configuration spawns three HSR robots simultaneously in the same Gazebo environment.

Launch with:

```bash
ros2 launch hsr_description multi_robot.launch.py
```

The robots spawn at different positions:

| Robot | X (m) | Y (m) |
|---|---:|---:|
| hsr_1 | 0.0 | 0.0 |
| hsr_2 | 1.5 | 0.0 |
| hsr_3 | -1.5 | 0.0 |

Each robot has an independent ROS 2 namespace, allowing individual control and sensor communication.

### Robot Namespaces

| Robot | Namespace | Velocity Topic |
|---|---|---|
| HSR 1 | `/hsr_1` | `/hsr_1/cmd_vel` |
| HSR 2 | `/hsr_2` | `/hsr_2/cmd_vel` |
| HSR 3 | `/hsr_3` | `/hsr_3/cmd_vel` |

All three robots have been successfully spawned and tested for independent movement.

## 6. Manual Robot Control

Open another Ubuntu terminal and source the ROS 2 workspace.

To move HSR 1:

```bash
ros2 topic pub -r 10 /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

To move HSR 2:

```bash
ros2 topic pub -r 10 /hsr_2/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

To move HSR 3:

```bash
ros2 topic pub -r 10 /hsr_3/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Press `Ctrl+C` to stop publishing commands.

To explicitly stop a robot, publish a zero-velocity command. For example:

```bash
ros2 topic pub --once /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

Replace `hsr_1` with the desired robot namespace.

### Verified Behavior

Each robot was tested individually using velocity commands.

- HSR 1 moved while HSR 2 and HSR 3 remained stationary.
- HSR 2 moved while HSR 1 and HSR 3 remained stationary.
- HSR 3 moved while HSR 1 and HSR 2 remained stationary.

This confirms independent velocity control for all three robots within the same simulation.

## 7. Sensors and ROS 2 Topics

The multi-robot configuration provides separate topic names for each robot.

Examples for HSR 1:

| Topic | Purpose |
|---|---|
| `/hsr_1/cmd_vel` | Velocity commands |
| `/hsr_1/odom` | Odometry |
| `/hsr_1/scan` | LiDAR data |
| `/hsr_1/front_range/scan` | Front distance sensing |
| `/hsr_1/camera/image_raw` | Camera image |
| `/hsr_1/camera/camera_info` | Camera calibration information |
| `/hsr_1/joint_states` | Joint states |

Equivalent topics are configured for `hsr_2` and `hsr_3`.

To inspect available topics:

```bash
ros2 topic list
```

To inspect a robot's LiDAR data:

```bash
ros2 topic echo /hsr_1/scan
```

To inspect odometry:

```bash
ros2 topic echo /hsr_1/odom
```

**Note:** Independent robot movement has been verified. Full sensor-stream validation and integration with autonomous navigation remain future development tasks.

## 8. Simulation Worlds

The package includes a standard testing environment:

```text
worlds/hsr_test_world.sdf
```

A separate human-detection environment is also available:

```text
worlds/hsr_human_detection_world.sdf
```

The human-detection environment contains two stationary victim models for camera and detection testing.

To launch the three-robot configuration using the human-detection world:

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/hsr_human_detection_world.sdf
```

This world and multi-robot combination requires additional validation.

## 9. Troubleshooting

### Multiple Gazebo instances

Running multiple Gazebo servers simultaneously can cause unexpected behavior, including missing robot models, incorrect simulation timing, and velocity commands appearing ineffective.

Close existing Gazebo instances before launching another simulation.

For WSL2 users, if old processes remain active, close Ubuntu terminals and run the following command in Windows PowerShell:

```powershell
wsl --shutdown
```

Reopen Ubuntu, source the workspace, and relaunch the simulation.

### Robot does not move

Verify that:

1. The correct robot namespace is being used.
2. The simulation is running.
3. No conflicting Gazebo instances are active.
4. The ROS 2 workspace is sourced.
5. The robot appears in Gazebo.

List spawned models:

```bash
gz model --list
```

Check available ROS 2 topics:

```bash
ros2 topic list
```

## 10. Development Status

| Feature | Status |
|---|---|
| Single-robot Gazebo simulation | Implemented |
| Three-robot spawning | Tested |
| Independent robot velocity control | Tested |
| Separate ROS 2 namespaces | Implemented |
| Multi-robot bridge configuration | Implemented |
| Per-robot sensor data validation | Pending |
| SLAM integration | Pending integration |
| A* path planning integration | Pending integration |
| CNN-based human detection integration | Pending integration |
| Coordinated autonomous multi-robot exploration | Future development |

## 11. Project Team

University of Central Florida, EGN4060C, Fall 2026

- Ethan Hacker
- Alfred Woodny Pierre
- Jahdiel Dones
- Yasmany Rodriguez

### Multi-Robot Simulation Contribution

The multi-robot Gazebo configuration was implemented and tested by Yasmany Rodriguez.

GitHub commit: [5f834de](https://github.com/EthanHakker/EGN4060C_F2026_G5/commit/5f834de)

The implementation adds three independently controllable HSR robots while preserving the original single-robot configuration.
