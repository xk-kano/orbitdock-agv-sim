# AGV Simulation Modeling Notes

This environment uses the same general modeling pattern found in widely used
open-source robot simulations:

- robot body in URDF/Xacro;
- world and static assets in SDF;
- drive and sensors exposed through Gazebo ROS plugins;
- simple visual detail kept separate from conservative collision geometry.

The default `husky_a200_agv` model follows the locally installed Gazebo
model-database Clearpath Husky A200 geometry. Mesh poses, wheel locations,
collision dimensions, and inertial values are kept in the same reference frame
so the visual root and physical root agree.

## Why This AGV Is More Than A Sketch

The model includes:

- imported Husky A200 body, top plate, bumper, rail, and wheel meshes;
- four wheel links placed at the source model coordinates;
- front and rear safety bumpers;
- side skirts and battery/access panels;
- four actuated wheel joints driven through Gazebo ROS diff drive;
- load deck and fork-pocket visual cues;
- 2D safety LiDAR, IMU, and front RGB camera;
- emergency stop and status tower;
- physical mass/inertia estimates and collision geometry;
- Gazebo differential-drive, LiDAR, IMU, and camera plugins.

## Scene Scope

The first scene is a compact warehouse cell with:

- concrete floor and boundary walls;
- pallet racks with post/beam/box detail;
- bollards;
- marked start zone;
- marked orbit/work zone;
- a rotating target with a visible orientation marker and docking face.

The rotating target has a real revolute joint and a small Gazebo model plugin
that drives the joint at constant angular velocity.
