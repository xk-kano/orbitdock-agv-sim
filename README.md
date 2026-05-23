# OrbitDock-AGV

ROS2/Gazebo simulation for AGV SLAM navigation, docking-ring pose estimation,
and orbit-following around a rotating target.

This repository contains a realistic AGV simulation environment scaffold:

- `agv_sim_description`: detailed URDF/Xacro AGV model;
- `agv_sim_gazebo`: Gazebo world, warehouse assets, rotating target, and target plugin;
- `agv_sim_bringup`: launch file to start the warehouse scene and spawn the AGV;
- `agv_sim_control`: keyboard teleop and control test nodes;
- `agv_sim_navigation`: SLAM Toolbox and Nav2 launch/configuration;
- `agv_sim_fixed_pose`: side-camera point-cloud CAD matching for target/ring pose;
- `agv_sim_orbit`: complete mission state machine and orbit-following controller;
- `config/agv_environment.yaml`: key modeling parameters.

The AGV model is `agv_pro_home`, a compact industrial chassis with visual
meshes, collision geometry, wheel links, LiDAR, IMU, front camera, side depth
camera, and ROS2 Gazebo control plugins.

## Build

From a ROS2 workspace that contains this repository:

```bash
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch agv_sim_bringup agv_warehouse.launch.py
```

The default launch starts `gzserver` headlessly, loads the warehouse world,
spawns `agv_pro_home` at the start zone, and loads the rotating target model.
This avoids common Gazebo Classic GUI crashes.

To open the Gazebo GUI as a separate process:

```bash
ros2 launch agv_sim_bringup agv_warehouse.launch.py gui:=true
```

## Control Topic

The differential drive plugin listens on:

```text
/agv/cmd_vel
```

Keyboard test:

```bash
ros2 run agv_sim_control keyboard_teleop
```

Optional faster/slower startup speed:

```bash
ros2 run agv_sim_control keyboard_teleop --ros-args -p linear_speed:=1.0 -p angular_speed:=1.4
```

Keys:

```text
W/S forward/backward
A/D rotate left/right
Z/C forward arcs
Q/E increase/decrease speed
Space stop
```

Useful sensor topics after launch:

```text
/agv/odom
/agv/scan
/agv/imu/data
/agv/front_camera/image_raw
```

## SLAM And Navigation

Mapping only:

```bash
ros2 launch agv_sim_navigation slam_mapping.launch.py gui:=true
```

Use the keyboard teleop in another terminal to drive around and build the map:

```bash
ros2 run agv_sim_control keyboard_teleop
```

Save the map from the repository root:

```bash
ros2 run nav2_map_server map_saver_cli -f maps/agv_warehouse
```

SLAM + Nav2 navigation:

```bash
ros2 launch agv_sim_navigation slam_nav.launch.py gui:=true
```

In RViz, use `2D Goal Pose` to send navigation goals. Nav2 publishes `/cmd_vel`;
`agv_sim_navigation/cmd_vel_relay` forwards it to `/agv/cmd_vel`.

## Complete Orbit Mission

Run the full workflow:

```bash
ros2 launch agv_sim_orbit full_mission.launch.py gui:=true rviz:=true
```

This starts Gazebo, SLAM Toolbox, Nav2, RViz, the side-camera CAD pose
estimator, and the orbit mission controller. The controller navigates near the
target, estimates the rotating target phase and angular velocity from point
cloud matching, orbits while keeping the docking ring centered in the side
camera, and then returns home.

## Design References

The modeling approach follows common open-source robotics practice:

- TurtleBot3 simulation: compact mobile robot URDF/Gazebo pattern;
- AWS RoboMaker small warehouse world: warehouse/logistics Gazebo scene structure.

The AGV chassis, target, rack, world geometry, and sensor integration in this
repository are project-specific to the current simulation workflow.
