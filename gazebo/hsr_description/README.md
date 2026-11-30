# HSR Description: ROS 2 and Gazebo Simulation Package

## Overview

The `hsr_description` package contains the robot description, Gazebo simulation configurations, launch files, and ROS-Gazebo bridge settings for the Hazardous Search and Rescue (HSR) robotics project.

The package supports both single-robot and multi-robot simulation using ROS 2 Jazzy and Gazebo Harmonic.

The multi-robot configuration allows three HSR robots to operate simultaneously in a shared environment, with separate namespaces for robot control and sensor communication.

The project also includes multiple hazardous-environment simulations containing stationary human targets for search-and-rescue testing.

## Package Structure

The main package components are organized as follows:

```text
hsr_description/
├── config/
│   └── ros_gz_bridge_multi.yaml
├── launch/
│   ├── sim.launch.py
│   └── multi_robot.launch.py
├── urdf/
│   ├── hsr_multi.urdf.xacro
│   └── hsr_multi.gazebo.xacro
├── worlds/
│   ├── hsr_test_world.sdf
│   ├── hsr_human_detection_world.sdf
│   ├── industrial_gas_leak.sdf
│   ├── collapsed_building.sdf
│   └── outdoor_disaster.sdf
├── CMakeLists.txt
└── package.xml
```

Additional robot description and configuration files may be present in these directories.

### Key Multi-Robot Files

| File | Purpose |
|---|---|
| `multi_robot.launch.py` | Launches three HSR robots in a shared Gazebo simulation |
| `hsr_multi.urdf.xacro` | Robot description configured for multi-robot operation |
| `hsr_multi.gazebo.xacro` | Gazebo-specific robot and sensor configuration |
| `ros_gz_bridge_multi.yaml` | ROS 2 and Gazebo topic bridging configuration |

## Requirements

The simulation was developed and tested using:

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3
- `colcon`
- `xacro`
- ROS-Gazebo integration packages

Required dependencies should be installed before building the package.

## Building the Package

Place the `hsr_description` package inside a ROS 2 workspace:

```text
~/hsr_ws/src/hsr_description/
```

Build the package:

```bash
cd ~/hsr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select hsr_description
source ~/hsr_ws/install/setup.bash
```

### Avoiding Duplicate Package Errors

If the GitHub repository and ROS 2 workspace are both located inside `~/hsr_ws`, `colcon` may discover two copies of the `hsr_description` package.

For example:

```text
Duplicate package names not supported:
- hsr_description:
  - EGN4060C_F2026_G5/gazebo/hsr_description
  - src/hsr_description
```

To resolve this, keep the active ROS 2 package in `src/hsr_description` and create a local `COLCON_IGNORE` marker inside the GitHub copy:

```bash
cd ~/hsr_ws
touch EGN4060C_F2026_G5/gazebo/hsr_description/COLCON_IGNORE
```

Then rebuild.

Do not commit the `COLCON_IGNORE` marker to GitHub.

Alternatively, keep the GitHub repository outside the ROS 2 workspace.

## Launching the Simulation

### Single Robot

To launch the original single-robot simulation:

```bash
ros2 launch hsr_description sim.launch.py
```

### Three Robots

To launch the multi-robot simulation:

```bash
ros2 launch hsr_description multi_robot.launch.py
```

The multi-robot configuration spawns three robots at the following starting coordinates:

| Robot | X (m) | Y (m) |
|---|---:|---:|
| `hsr_1` | 0.0 | 0.0 |
| `hsr_2` | 1.5 | 0.0 |
| `hsr_3` | -1.5 | 0.0 |

Each robot has independent ROS 2 communication topics.

## Available Gazebo Worlds

The package includes five simulation environments.

| World | File | Human Targets |
|---|---|---:|
| Standard Test World | `hsr_test_world.sdf` | 0 |
| Human Detection World | `hsr_human_detection_world.sdf` | 2 |
| Industrial Gas Leak | `industrial_gas_leak.sdf` | 2 |
| Collapsed Building | `collapsed_building.sdf` | 3 |
| Outdoor Disaster | `outdoor_disaster.sdf` | 3 |

### Industrial Gas Leak

A factory-style environment containing storage tanks, industrial machinery, equipment racks, and pipes.

Two human targets are positioned near industrial obstacles.

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/industrial_gas_leak.sdf
```

### Collapsed Building

A damaged building environment containing broken walls, rubble, and fallen structural columns.

Three human targets are distributed throughout the building.

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/collapsed_building.sdf
```

### Outdoor Disaster

An outdoor environment containing trees, concrete barriers, rocks, and shipping crates.

Three human targets are distributed across the search area.

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/outdoor_disaster.sdf
```

### Human Detection Test World

An indoor test environment with two human models.

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/hsr_human_detection_world.sdf
```

## Multi-Robot Communication

The robots use separate namespaces to distinguish their commands and sensor data.

| Robot | Velocity Topic | Odometry Topic | LiDAR Topic |
|---|---|---|---|
| `hsr_1` | `/hsr_1/cmd_vel` | `/hsr_1/odom` | `/hsr_1/scan` |
| `hsr_2` | `/hsr_2/cmd_vel` | `/hsr_2/odom` | `/hsr_2/scan` |
| `hsr_3` | `/hsr_3/cmd_vel` | `/hsr_3/odom` | `/hsr_3/scan` |

Camera image topics follow the same namespace pattern:

```text
/hsr_1/camera/image_raw
/hsr_2/camera/image_raw
/hsr_3/camera/image_raw
```

The `ros_gz_bridge_multi.yaml` configuration supports communication between Gazebo and ROS 2.

### Testing Independent Movement

To move the first robot:

```bash
ros2 topic pub -r 10 /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Press `Ctrl+C` to stop publishing, then send a zero-velocity command:

```bash
ros2 topic pub --once /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

Replace `hsr_1` with `hsr_2` or `hsr_3` to control the other robots.

To inspect the available ROS 2 topics:

```bash
ros2 topic list
```

## Robot Sensors

The simulated HSR robot includes several sensor components designed to support navigation, perception, and search-and-rescue operations.

| Sensor | Intended Function |
|---|---|
| LiDAR | Environmental scanning and obstacle detection |
| Camera | Visual perception and human detection |
| IMU | Orientation and motion measurements |
| Distance Sensor | Detection of nearby obstacles |

Sensor topic availability and data rates should be verified for each robot.

For example, to inspect the first robot's LiDAR data:

```bash
ros2 topic echo /hsr_1/scan --once
```

To inspect camera message information:

```bash
ros2 topic info /hsr_1/camera/image_raw
```

## Human Detection Targets

The simulation environments use the Gazebo Fuel `Standing person` model:

```text
https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person
```

The human models are included directly in the SDF world files.

Each human has a unique name and position, such as:

```xml
<include>
  <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person</uri>
  <name>victim_1</name>
  <pose>-6 5.5 0 0 0 1.2</pose>
</include>
```

The six pose values represent:

```text
x y z roll pitch yaw
```

These positions can be modified to create different search scenarios.

An internet connection may be required to download the human model from Gazebo Fuel when it is first used.

## Current Testing Status

### Successfully Demonstrated

- Single-robot Gazebo simulation.
- Three robots spawning simultaneously.
- Independent velocity control of the three robots.
- Loading multiple hazardous environments.
- Human models appearing correctly in each hazardous environment.
- ROS 2 and Gazebo multi-robot integration for basic control.

### Further Integration and Validation

- SLAM-based mapping.
- Autonomous exploration.
- A* path planning and navigation.
- CNN-based human detection.
- Verification of independent sensor streams across all three robots.
- Quantitative testing across the different hazardous environments.

The presence of human models in Gazebo does not by itself confirm successful CNN-based human detection.

## Project Objective

The purpose of the HSR simulation package is to provide a repeatable testing environment for a multi-robot search-and-rescue system.

By testing across industrial, collapsed-building, and outdoor disaster scenarios, the project can evaluate how robot navigation, mapping, and perception perform under different environmental conditions.

Future testing should focus on measurable outcomes such as navigation success, mapping coverage, human-detection accuracy, and search completion time.
