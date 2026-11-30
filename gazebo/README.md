# Gazebo Simulation

## Robotic Search in Hazardous Environments

This directory contains the Gazebo simulation environment for our EGN4060C Introduction to Robotics project at the University of Central Florida.

Our project focuses on developing a multi-robot search-and-rescue system capable of navigating hazardous environments, identifying potential victims, and supporting autonomous exploration.

The simulation uses ROS 2 Jazzy and Gazebo Harmonic to model and test the robots before integrating autonomous navigation and human detection.

## Software Requirements

- Ubuntu 24.04 (native installation or WSL2)
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3
- `colcon`
- `xacro`
- `ros_gz_sim`
- `ros_gz_bridge`
- `robot_state_publisher`

## Directory Structure

```text
gazebo/
├── README.md
├── custom_msg_ws/
└── hsr_description/
    ├── config/
    ├── docs/
    ├── hooks/
    ├── launch/
    ├── meshes/
    ├── scripts/
    ├── urdf/
    ├── worlds/
    └── ...
```

- `hsr_description/` contains the robot model, Gazebo plugins, simulation worlds, launch files, and ROS 2 bridge configurations.
- `custom_msg_ws/` contains custom ROS 2 interface development files.

See [hsr_description/README.md](hsr_description/README.md) for robot-specific documentation.

## Installation and Setup

### 1. Clone the Repository

```bash
git clone https://github.com/EthanHakker/EGN4060C_F2026_G5.git
```

### 2. Create a ROS 2 Workspace

```bash
mkdir -p ~/hsr_ws/src
cp -r ~/EGN4060C_F2026_G5/gazebo/hsr_description ~/hsr_ws/src/
```

### 3. Build the Workspace

```bash
source /opt/ros/jazzy/setup.bash
cd ~/hsr_ws
colcon build --symlink-install
source install/setup.bash
```

### 4. Source the Workspace

In each new Ubuntu terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

## Running the Simulation

### Single-Robot Simulation

Launch the original HSR simulation:

```bash
ros2 launch hsr_description sim.launch.py
```

This launches the original single-robot environment.

### Multi-Robot Simulation

Launch three robots simultaneously:

```bash
ros2 launch hsr_description multi_robot.launch.py
```

The simulation spawns three robots:

| Robot | Namespace | Initial Position (X, Y) |
|---|---|---|
| HSR 1 | `/hsr_1` | (0.0, 0.0) |
| HSR 2 | `/hsr_2` | (1.5, 0.0) |
| HSR 3 | `/hsr_3` | (-1.5, 0.0) |

Each robot uses independent ROS 2 topics for movement and sensor communication.

All three robots have been successfully spawned and individually tested for independent movement.

## Manual Robot Control

Open another terminal and source the ROS 2 workspace.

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

Press `Ctrl+C` to stop publishing.

To explicitly command a robot to stop:

```bash
ros2 topic pub --once /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

Replace `hsr_1` with the desired robot namespace.

## Simulation Worlds

The package contains two environments:

**Standard Test World**

```text
hsr_description/worlds/hsr_test_world.sdf
```

Used for general robot testing and movement verification.

**Human Detection World**

```text
hsr_description/worlds/hsr_human_detection_world.sdf
```

Contains two stationary human models for testing camera-based detection.

The human-detection world has been used with the original single-robot simulation. Its compatibility with the three-robot configuration still requires validation.

## Troubleshooting

### Gazebo Does Not Spawn All Robots

Check that no other Gazebo simulations are running.

Multiple Gazebo server instances can cause conflicting simulations, incorrect timing, or missing robot models.

For WSL2 users, close Ubuntu and Gazebo windows, then run the following command in Windows PowerShell:

```powershell
wsl --shutdown
```

Reopen Ubuntu, source the workspace, and launch the simulation again.

### Robot Does Not Move

Verify that:

- The correct robot namespace is being used.
- The simulation is running.
- The ROS 2 workspace has been sourced.
- No conflicting Gazebo instances are running.

Useful commands:

```bash
gz model --list
ros2 topic list
ros2 node list
```

## Development Status

| Feature | Status |
|---|---|
| Original single-robot simulation | Implemented |
| Three-robot spawning | Tested |
| Independent velocity control | Tested |
| Separate robot namespaces | Implemented |
| ROS 2/Gazebo bridge configuration | Implemented |
| Per-robot sensor validation | Pending |
| SLAM integration | Pending |
| A* navigation integration | Pending |
| CNN human detection integration | Pending |
| Autonomous multi-robot coordination | Future development |

## Project Team

University of Central Florida

EGN4060C: Introduction to Robotics, Fall 2026

- Ethan Hacker
- Alfred Woodny Pierre
- Jahdiel Dones
- Yasmany Rodriguez

Repository: https://github.com/EthanHakker/EGN4060C_F2026_G5
