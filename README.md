# ros2_gazebo_mobile_robot_pet_feeder_simulation
A ROS 2 and Gazebo simulation for an autonomous robot featuring waypoint navigation, LiDAR-based obstacle avoidance, and a custom control GUI.
## Key Features
* Waypoint Navigation: Uses simulated Odometry and IMU feedback to track and navigate to predefined target coordinates in a continuous loop.
* Obstacle Avoidance: Real-time simulated LiDAR processing overrides waypoint control to maneuver around obstacles, resuming its original path once clear.
* Custom Control GUI: A dedicated ROS 2 node providing a graphical interface with Start/Stop buttons to manage the simulation flow.
* Unified Launch System: Clean launch files integrating the robot's URDF, physics, and control nodes, comprehensively tested in RViz.

## Simulation Stack
* Framework: ROS 2
* Environments: Gazebo, RViz
* Languages: Python / C++
* Simulated Sensors: LiDAR, IMU, Odometry
