## Multi-Robot Hazardous Environment Simulations

The project supports three HSR robots operating simultaneously in Gazebo Harmonic, with independent ROS 2 namespaces and control topics.

Three additional hazardous environments have been developed to evaluate the robot system across different search-and-rescue scenarios. Each environment contains stationary human models that serve as potential targets for human-detection testing.

### Available Simulation Environments

| Environment | World File | Human Targets | Description |
|---|---|---|---|
| Standard Test World | `hsr_test_world.sdf` | 0 | Basic testing of robot movement and sensors |
| Human Detection World | `hsr_human_detection_world.sdf` | 2 | Indoor environment with stationary human models |
| Industrial Gas Leak | `industrial_gas_leak.sdf` | 2 | Factory environment containing storage tanks, machinery, pipes, and equipment racks |
| Collapsed Building | `collapsed_building.sdf` | 3 | Damaged structure containing rubble, broken walls, and fallen columns |
| Outdoor Disaster | `outdoor_disaster.sdf` | 3 | Outdoor environment containing trees, rocks, concrete barriers, and shipping crates |

All three new hazardous environments have been visually tested with three robots and their respective human targets.

### Running the Multi-Robot Simulation

After building the `hsr_description` package, source ROS 2 and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hsr_ws/install/setup.bash
```

To launch the default multi-robot simulation:

```bash
ros2 launch hsr_description multi_robot.launch.py
```

To launch a specific hazardous environment, use the `world` argument with the absolute path to the desired SDF file.

**Industrial Gas Leak:**

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/industrial_gas_leak.sdf
```

**Collapsed Building:**

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/collapsed_building.sdf
```

**Outdoor Disaster:**

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/outdoor_disaster.sdf
```

**Human Detection Test World:**

```bash
ros2 launch hsr_description multi_robot.launch.py \
world:=$HOME/hsr_ws/src/hsr_description/worlds/hsr_human_detection_world.sdf
```

These commands assume the ROS 2 workspace is located at `~/hsr_ws`. Adjust the paths if using a different workspace.

### Independent Robot Control

The multi-robot launch configuration spawns three robots with separate namespaces:

| Robot | Velocity Command Topic |
|---|---|
| `hsr_1` | `/hsr_1/cmd_vel` |
| `hsr_2` | `/hsr_2/cmd_vel` |
| `hsr_3` | `/hsr_3/cmd_vel` |

To move the first robot forward:

```bash
ros2 topic pub -r 10 /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.3}, angular: {z: 0.0}}"
```

Replace `hsr_1` with `hsr_2` or `hsr_3` to control another robot.

Press `Ctrl+C` to stop publishing. To explicitly command the robot to stop:

```bash
ros2 topic pub --once /hsr_1/cmd_vel geometry_msgs/msg/Twist \
"{linear: {x: 0.0}, angular: {z: 0.0}}"
```

### Human Targets

The hazardous environments include stationary human models sourced from Gazebo Fuel:

`https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person`

The models are positioned throughout the environments to represent potential victims in search-and-rescue scenarios.

Some targets are partially obscured by environmental obstacles, providing opportunities to evaluate camera-based human detection from different viewpoints.

An internet connection may be required when loading the models for the first time.

### Current Validation Status

**Successfully demonstrated:**
- Three robots spawning simultaneously in the same Gazebo world.
- Independent robot velocity control through namespaced ROS 2 topics.
- Loading the industrial, collapsed-building, and outdoor disaster environments.
- Loading two human models in the industrial environment.
- Loading three human models in the collapsed-building environment.
- Loading three human models in the outdoor environment.

**Further testing and integration:**
- Autonomous exploration and navigation.
- SLAM-based mapping in each environment.
- A* path planning and obstacle avoidance.
- CNN-based human detection using robot camera feeds.
- Quantitative evaluation of search coverage, detection success, and navigation performance.

These scenarios support the project's goal of evaluating robotic search-and-rescue capabilities across multiple hazardous environments.
