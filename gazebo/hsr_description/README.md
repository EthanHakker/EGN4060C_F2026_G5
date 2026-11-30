# HSR Robot Description and Multi-Robot Simulation

## Overview

The `hsr_description` ROS 2 package contains the robot model, simulation configuration, sensors, Gazebo plugins, and launch files for the Robotic Search in Hazardous Environments project.

The package supports both the original single-robot simulation and an additional three-robot configuration.

The multi-robot implementation allows three HSR robots to operate simultaneously within the same Gazebo world while maintaining independent velocity control and separate ROS 2 topic namespaces.

## Robot Design

The simulated HSR robot is a four-wheeled mobile search-and-rescue platform designed for operation in hazardous environments.

The robot includes:

- Four-wheel mobile base
- LiDAR sensor
- Camera with pan-tilt functionality
- Front distance sensor
- IMU
- Additional sensing components

The robot was originally designed in CAD and exported for simulation in Gazebo.

### Approximate Physical Specifications

| Parameter | Value |
|---|---|
| Chassis dimensions | 400 × 300 × 120 mm |
| Chassis material | Aluminum 6061 |
| Wheel diameter | 150 mm |
| Wheel width | 30 mm |
| Overall envelope | 430 × 400 × 340 mm |
| Approximate total mass | 6.67 kg |
| Ground clearance | 65 mm |

These dimensions describe the modeled robot configuration.

## Package Structure

```text
hsr_description/
├── config/
│   ├── ros_gz_bridge_multi.yaml
│   └── ...
├── docs/
├── hooks/
├── launch/
│   ├── sim.launch.py
│   ├── multi_robot.launch.py
│   └── ...
├── meshes/
├── scripts/
├── urdf/
│   ├── hsr_multi.urdf.xacro
│   ├── hsr_multi.gazebo.xacro
│   └── ...
├── worlds/
│   ├── hsr_test_world.sdf
│   └── hsr_human_detection_world.sdf
└── README.md
```

## Single-Robot Configuration

The original simulation is launched using:

```bash
ros2 launch hsr_description sim.launch.py
```

This configuration uses the original robot description, Gazebo plugins, and ROS 2 topics.

The original single-robot files are preserved to maintain compatibility with existing development.

## Multi-Robot Configuration

The multi-robot system is launched using:

```bash
ros2 launch hsr_description multi_robot.launch.py
```

This launch file starts Gazebo, generates the robot descriptions, spawns three independent robot models, and configures the ROS 2/Gazebo topic bridges.

### Robot Spawn Locations

| Robot | X (m) | Y (m) | Namespace |
|---|---:|---:|---|
| hsr_1 | 0.0 | 0.0 | `/hsr_1` |
| hsr_2 | 1.5 | 0.0 | `/hsr_2` |
| hsr_3 | -1.5 | 0.0 | `/hsr_3` |

### Multi-Robot Files

**`launch/multi_robot.launch.py`**

Launches Gazebo and spawns three robots at separate locations. Each robot receives an independent namespace and robot state publisher.

**`urdf/hsr_multi.urdf.xacro`**

Contains the robot description used by the multi-robot simulation.

Introduces the `robot_namespace` argument, allowing the same robot model to be instantiated multiple times.

**`urdf/hsr_multi.gazebo.xacro`**

Contains the Gazebo plugin and sensor configuration for the multi-robot system.

Uses robot-specific topic names and frame identifiers to avoid conflicts between the three robots.

**`config/ros_gz_bridge_multi.yaml`**

Defines the ROS 2/Gazebo bridges for the multi-robot system.

Provides separate topic mappings for each robot while sharing the simulation clock.

## ROS 2 Namespaces and Topics

Each robot publishes and subscribes to topics using its own namespace.

| Function | HSR 1 | HSR 2 | HSR 3 |
|---|---|---|---|
| Velocity | `/hsr_1/cmd_vel` | `/hsr_2/cmd_vel` | `/hsr_3/cmd_vel` |
| Odometry | `/hsr_1/odom` | `/hsr_2/odom` | `/hsr_3/odom` |
| LiDAR | `/hsr_1/scan` | `/hsr_2/scan` | `/hsr_3/scan` |
| Camera | `/hsr_1/camera/image_raw` | `/hsr_2/camera/image_raw` | `/hsr_3/camera/image_raw` |

Additional namespaced topics include:

```text
/hsr_1/front_range/scan
/hsr_1/camera/camera_info
/hsr_1/camera_pan/cmd_pos
/hsr_1/joint_states
/hsr_1/tf
```

Equivalent topics are configured for HSR 2 and HSR 3.

The multi-robot bridge configuration includes 28 bridge entries, including a shared `/clock` bridge.

### Checking Available Topics

```bash
ros2 topic list
```

### Checking LiDAR Data

```bash
ros2 topic echo /hsr_1/scan
```

### Checking Camera Data

```bash
ros2 topic hz /hsr_1/camera/image_raw
```

### Checking Odometry

```bash
ros2 topic echo /hsr_1/odom
```

Sensor topics are configured, but complete validation of all three robots' sensor streams is still pending.

## Independent Robot Movement

Each robot can be controlled individually using its velocity topic.

Example for HSR 1:

```bash
ros2 topic pub -r 10 /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Example for HSR 2:

```bash
ros2 topic pub -r 10 /hsr_2/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Example for HSR 3:

```bash
ros2 topic pub -r 10 /hsr_3/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Stop continuous publishing with `Ctrl+C`, then explicitly publish zero velocity if necessary.

### Verification Results

The three-robot simulation was successfully launched in Gazebo.

Each robot was individually commanded to move forward.

**Test 1:** HSR 1 moved while HSR 2 and HSR 3 remained stationary.

**Test 2:** HSR 2 moved while HSR 1 and HSR 3 remained stationary.

**Test 3:** HSR 3 moved while HSR 1 and HSR 2 remained stationary.

All three tests passed, demonstrating independent robot velocity control.

Simultaneous autonomous navigation and coordinated exploration have not yet been validated.

## Simulation Worlds

### Standard Test Environment

```text
worlds/hsr_test_world.sdf
```

The default environment used for testing robot spawning, movement, and Gazebo functionality.

### Human Detection Environment

```text
worlds/hsr_human_detection_world.sdf
```

Contains two stationary human models intended for camera-based human detection testing.

The multi-robot launch file supports selecting a different world through its `world` argument.

Example:

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/hsr_human_detection_world.sdf
```

The three-robot configuration has not yet been fully tested in this environment.

## Integration With Autonomous Systems

The multi-robot configuration provides the simulation foundation for the following project components.

### SLAM

Each robot has a separately configured LiDAR topic for mapping and localization.

SLAM integration will require appropriate robot-specific topic remapping and coordinate-frame configuration.

### A* Path Planning

A* navigation can use robot-specific maps, localization data, and planned routes.

Each robot's velocity commands can be sent independently through its `/cmd_vel` topic.

### CNN Human Detection

Each robot has a separately configured camera topic intended to support image-based human detection.

The human-detection world provides simulated victim models for testing.

### Multi-Robot Coordination

Future development may include:

- Autonomous navigation for each robot
- Independent mapping and exploration
- Sharing information between robots
- Coordinated search strategies
- Human detection and victim localization

## Troubleshooting

### Missing Robots or Unexpected Simulation Behavior

Multiple Gazebo server instances may interfere with robot spawning or topic communication.

Check the active models:

```bash
gz model --list
```

If using WSL2 and multiple Gazebo instances remain active, close the Ubuntu terminals and execute the following command in Windows PowerShell:

```powershell
wsl --shutdown
```

Restart Ubuntu, source the ROS 2 workspace, and relaunch the simulation.

### Missing ROS 2 Topics

Verify that the workspace has been sourced:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

Then check:

```bash
ros2 topic list
ros2 node list
```

## Development Status

| Component | Status |
|---|---|
| Original single-robot simulation | Implemented |
| Three-robot spawning | Tested |
| Independent robot movement | Tested |
| Separate robot namespaces | Implemented |
| ROS 2/Gazebo topic bridging | Implemented |
| Per-robot sensor validation | Pending |
| SLAM integration | Pending |
| A* path planning | Pending |
| CNN human detection | Pending |
| Autonomous multi-robot coordination | Future development |

## Contributors

EGN4060C, Fall 2026

University of Central Florida

- Ethan Hacker
- Alfred Woodny Pierre
- Jahdiel Dones
- Yasmany Rodriguez

### Multi-Robot Simulation

The multi-robot configuration was implemented and tested by Yasmany Rodriguez.

Commit: [5f834de](https://github.com/EthanHakker/EGN4060C_F2026_G5/commit/5f834de)
