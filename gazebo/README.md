# Gazebo Simulation

## Robotic Search in Hazardous Environments

This directory contains the ROS 2 and Gazebo simulation environment for our EGN4060C Introduction to Robotics project at the University of Central Florida.

The project aims to develop a multi-robot search-and-rescue system capable of navigating hazardous environments, identifying potential victims, and supporting autonomous exploration.

The simulation supports both a single-robot configuration and a three-robot configuration, with independent ROS 2 namespaces and controls.

## 1. Software Requirements

The simulation was developed and tested using:

- Ubuntu 24.04 (native installation or Windows WSL2)
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3
- `colcon`
- `xacro`
- `ros_gz_sim`
- `ros_gz_bridge`
- `robot_state_publisher`

### Installing Dependencies

If ROS 2 Jazzy and Gazebo Harmonic are already installed, skip to Section 2.

For a new Ubuntu 24.04 installation, follow the official installation guides:

- [ROS 2 Jazzy Installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [Gazebo Harmonic Installation](https://gazebosim.org/docs/harmonic/install_ubuntu/)

After installing ROS 2 Jazzy, install the additional packages:

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  ros-jazzy-xacro \
  ros-jazzy-ros-gz \
  ros-jazzy-robot-state-publisher
```

These commands assume the ROS 2 Jazzy package repositories have already been configured.

## 2. Repository Structure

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
    └── README.md
```

**`hsr_description/`**

Contains the robot model, simulation worlds, Gazebo plugins, launch files, and ROS 2 bridge configurations.

**`custom_msg_ws/`**

Contains custom ROS 2 interface development files.

For additional technical information about the robot and its multi-robot configuration, see [hsr_description/README.md](hsr_description/README.md).

## 3. Initial Setup

These steps only need to be completed once when setting up the project on a new computer.

### Step 1: Clone the GitHub Repository

Open an Ubuntu terminal and run:

```bash
cd ~
git clone https://github.com/EthanHakker/EGN4060C_F2026_G5.git
```

### Step 2: Create the ROS 2 Workspace

```bash
mkdir -p ~/hsr_ws/src
```

Copy the robot package into the workspace:

```bash
cp -r ~/EGN4060C_F2026_G5/gazebo/hsr_description ~/hsr_ws/src/
```

### Step 3: Build the Workspace

```bash
source /opt/ros/jazzy/setup.bash
cd ~/hsr_ws
colcon build --symlink-install
```

Once the build completes:

```bash
source ~/hsr_ws/install/setup.bash
```

The package should now be available to ROS 2.

### Step 4: Verify the Installation

Run:

```bash
ros2 pkg list | grep hsr_description
```

If `hsr_description` appears in the output, ROS 2 recognizes the package.

You can also verify that the launch files are installed:

```bash
ls ~/hsr_ws/install/hsr_description/share/hsr_description/launch/
```

You should see `sim.launch.py` and `multi_robot.launch.py`, among other launch files.

## 4. Starting the Simulation

After completing the initial setup, only the following commands are needed to start the simulation.

### Step 1: Open Ubuntu

Source ROS 2 and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

### Step 2: Choose a Simulation Mode

**Single-Robot Simulation**

```bash
ros2 launch hsr_description sim.launch.py
```

Launches the original single HSR robot.

**Three-Robot Simulation**

```bash
ros2 launch hsr_description multi_robot.launch.py
```

Launches three independently controllable HSR robots simultaneously in Gazebo.

The three-robot simulation is the configuration used for the multi-robot search-and-rescue project.

## 5. Choosing a Simulation World

The simulation includes multiple environments, called *worlds*.

A world is a Gazebo `.sdf` file that defines the simulation environment, including the ground, objects, and other models.

**The world is selected when launching the simulation. You do not need to modify any Python, URDF, or SDF files to switch worlds.**

### Option A: Standard Test World (Default)

```bash
ros2 launch hsr_description multi_robot.launch.py
```

This automatically loads:

```text
hsr_test_world.sdf
```

This is the default environment used for testing robot spawning and movement.

Use this world when testing:

- Robot movement
- Velocity commands
- Robot spawning
- ROS 2 communication
- Basic Gazebo functionality

This configuration has been successfully tested with all three robots.

### Option B: Human Detection World

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/hsr_human_detection_world.sdf
```

This loads:

```text
hsr_human_detection_world.sdf
```

The environment contains two stationary human models intended for victim detection testing.

Use this world when working on:

- Camera-based human detection
- CNN integration
- Victim identification
- Search-and-rescue scenarios

The human-detection world has previously been used with the original single-robot simulation. Its operation with all three robots still requires validation.

### Option C: Custom World

To load any other compatible `.sdf` world, specify its absolute path:

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=/absolute/path/to/your_world.sdf
```

### World Selection Summary

| Desired Simulation | Command |
|---|---|
| Single robot | `ros2 launch hsr_description sim.launch.py` |
| Three robots, standard world | `ros2 launch hsr_description multi_robot.launch.py` |
| Three robots, human detection world | `ros2 launch hsr_description multi_robot.launch.py world:=$HOME/hsr_ws/src/hsr_description/worlds/hsr_human_detection_world.sdf` |
| Three robots, custom world | `ros2 launch hsr_description multi_robot.launch.py world:=/absolute/path/to/world.sdf` |

**Important:** Close the current simulation before switching worlds. Avoid running multiple Gazebo servers simultaneously.

## 6. Three-Robot Configuration

The multi-robot simulation spawns three HSR robots at separate locations.

| Robot | Namespace | X (m) | Y (m) |
|---|---|---:|---:|
| HSR 1 | `/hsr_1` | 0.0 | 0.0 |
| HSR 2 | `/hsr_2` | 1.5 | 0.0 |
| HSR 3 | `/hsr_3` | -1.5 | 0.0 |

Each robot has its own ROS 2 namespace, allowing independent control and sensor communication.

The original single-robot configuration remains available and is not replaced by the multi-robot implementation.

## 7. Controlling the Robots

After launching the simulation, open a second Ubuntu terminal.

Source the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

### Move HSR 1

```bash
ros2 topic pub -r 10 /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

### Move HSR 2

```bash
ros2 topic pub -r 10 /hsr_2/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

### Move HSR 3

```bash
ros2 topic pub -r 10 /hsr_3/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Each command publishes a forward velocity of 0.3 m/s to the selected robot.

Press `Ctrl+C` to stop publishing commands.

### Stop a Robot

To explicitly stop HSR 1:

```bash
ros2 topic pub --once /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

Replace `hsr_1` with `hsr_2` or `hsr_3` as needed.

### Verified Results

All three robots have been tested for independent movement.

- HSR 1 moved while HSR 2 and HSR 3 remained stationary.
- HSR 2 moved while HSR 1 and HSR 3 remained stationary.
- HSR 3 moved while HSR 1 and HSR 2 remained stationary.

All three independent movement tests passed.

## 8. ROS 2 Topics and Sensors

The multi-robot configuration uses separate ROS 2 topics for each robot.

| Function | HSR 1 | HSR 2 | HSR 3 |
|---|---|---|---|
| Velocity | `/hsr_1/cmd_vel` | `/hsr_2/cmd_vel` | `/hsr_3/cmd_vel` |
| Odometry | `/hsr_1/odom` | `/hsr_2/odom` | `/hsr_3/odom` |
| LiDAR | `/hsr_1/scan` | `/hsr_2/scan` | `/hsr_3/scan` |
| Camera | `/hsr_1/camera/image_raw` | `/hsr_2/camera/image_raw` | `/hsr_3/camera/image_raw` |

### View Available Topics

```bash
ros2 topic list
```

### Check LiDAR Data

```bash
ros2 topic echo /hsr_1/scan
```

### Check Odometry

```bash
ros2 topic echo /hsr_1/odom
```

### Check Camera Publishing Rate

```bash
ros2 topic hz /hsr_1/camera/image_raw
```

Replace `hsr_1` with the desired robot namespace.

The multi-robot topic configuration is implemented, but complete sensor validation for all three robots is still pending.

## 9. Updating the Simulation From GitHub

If new changes are pushed to the repository, update the local clone:

```bash
cd ~/EGN4060C_F2026_G5
git pull origin main
```

If using the copied-workspace setup described in Section 3, the updated repository files must also be copied into the ROS 2 workspace.

After ensuring there are no local workspace changes that need to be preserved:

```bash
cp -r ~/EGN4060C_F2026_G5/gazebo/hsr_description/. \
~/hsr_ws/src/hsr_description/
```

Rebuild:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/hsr_ws
colcon build --symlink-install
source install/setup.bash
```

The updated simulation can now be launched normally.

**Note:** The repository clone and ROS 2 workspace are separate directories. Changes made in one directory are not automatically reflected in the other.

## 10. Troubleshooting

### Gazebo Does Not Spawn All Three Robots

Check which models are currently loaded:

```bash
gz model --list
```

The three-robot simulation should contain:

```text
hsr_1
hsr_2
hsr_3
```

If robots are missing, verify that no other Gazebo simulations are running.

Multiple Gazebo server instances can cause conflicting simulation states, incorrect timing, or robot spawning issues.

### WSL2: Multiple Gazebo Instances

If Gazebo continues running after closing terminals, close all Ubuntu and Gazebo windows.

Open Windows PowerShell and run:

```powershell
wsl --shutdown
```

Reopen Ubuntu and source the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

Then relaunch the simulation.

### Robot Does Not Move

Check that:

1. The correct namespace is being used.
2. The robot appears in Gazebo.
3. The simulation is running.
4. The ROS 2 workspace is sourced.
5. No conflicting Gazebo instances are active.

Useful commands:

```bash
ros2 topic list
ros2 node list
gz model --list
```

### ROS 2 Package Not Found

Make sure the workspace has been built and sourced:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/hsr_ws
colcon build --symlink-install
source install/setup.bash
```

Then try launching the simulation again.

### Gazebo Runs Slowly

Running three robots simultaneously requires more computing resources than the original single-robot simulation.

Each robot contains multiple sensors and Gazebo plugins.

If performance is poor:

- Close unnecessary applications.
- Avoid running multiple Gazebo instances.
- Use the standard testing world for initial troubleshooting.
- Check CPU and memory usage.

## 11. Development Status

| Feature | Status |
|---|---|
| Original single-robot simulation | Implemented |
| Three-robot spawning | Tested |
| Independent robot velocity control | Tested |
| Separate ROS 2 namespaces | Implemented |
| Multi-robot ROS 2/Gazebo bridge configuration | Implemented |
| Per-robot sensor validation | Pending |
| Three robots in human detection world | Pending validation |
| SLAM integration | Pending |
| A* navigation integration | Pending |
| CNN human detection integration | Pending |
| Autonomous multi-robot coordination | Future development |

## 12. Project Team

**University of Central Florida**

EGN4060C: Introduction to Robotics

Fall 2026

Team Members:

- Ethan Hacker
- Alfred Woodny Pierre
- Jahdiel Dones
- Yasmany Rodriguez

### Multi-Robot Simulation

The three-robot Gazebo configuration was implemented and tested by Yasmany Rodriguez.

The implementation introduces separate ROS 2 namespaces, independent robot controls, and a multi-robot launch configuration while preserving the original single-robot simulation.

[Multi-Robot Implementation Commit](https://github.com/EthanHakker/EGN4060C_F2026_G5/commit/5f834de)

### GitHub Repository

https://github.com/EthanHakker/EGN4060C_F2026_G5
