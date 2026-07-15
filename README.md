# Autonomous Mobile Robot – Pet Feeder Simulation (ROS 2 + Gazebo)

A ROS 2 and Gazebo simulation of a differential-drive mobile robot that patrols a loop of fixed waypoints and dispenses food into a bowl through a screw/auger actuator, with reactive obstacle avoidance and a simple GUI for mission control.

## Overview

The robot autonomously visits a sequence of feeding-station waypoints, rotates to a target heading at each stop, runs a screw-driven dispenser for a timed interval, then backs off and continues its route. If an obstacle blocks its path, a separate avoidance behavior takes over, steers around it, and hands control back to the navigation node once the way is clear.

## Key Features

- **Waypoint navigation** – An 8-state controller (`waypoints_control.py`) fuses IMU heading with wheel odometry to estimate pose, drives to each waypoint in a continuous loop, holds a target orientation, times the dispensing action, and reverses clear before moving on.
- **Obstacle avoidance** – A dual-LiDAR node (`obstacle_avoidance.py`) runs its own 6-state behavior (wait → turn → move → check → return) that overrides velocity commands to route around obstacles without losing the robot's place in the waypoint sequence.
- **Automated dispensing** – A dedicated velocity-controlled screw joint, coordinated with the navigation state machine, only runs while the robot is stopped and settled at a waypoint.
- **Dynamic test obstacles** – `barrier_spawner.py` procedurally spawns a temporary obstacle model into the world when the robot approaches a set point, then removes it, for repeatable obstacle-avoidance testing.
- **Mission control GUI** – A Tkinter-based ROS 2 node (`start_stop_node.py`) with Start/Stop buttons that gates both navigation and avoidance behavior and issues an explicit stop command on halt.
- **Full simulation stack** – URDF/xacro robot description, custom Gazebo world, and a `ros_gz_bridge` layer connecting simulated LiDAR (x2), IMU, and odometry to ROS 2 topics.

## Package Structure

```
mobile_robot_sim/
├── config/
│   ├── joint_controllers.yaml       # ros2_control: diff drive + screw controller
│   └── joint_names_Robot_Body_URDF.yaml
├── launch/
│   ├── mobile_robot_gz.launch.py    # main simulation launch
│   └── display_rviz.launch.py       # RViz visualization
├── meshes/                          # robot, wheel, bowl and screw STL meshes
├── rviz/
│   └── config.rviz
├── scripts/
│   ├── waypoints_control.py         # waypoint navigation state machine
│   ├── obstacle_avoidance.py        # dual-LiDAR avoidance state machine
│   ├── barrier_spawner.py           # dynamic obstacle spawner
│   └── start_stop_node.py           # Tkinter start/stop GUI
├── urdf/
│   └── Robot_Body_URDF.urdf
├── world/
│   └── my_world.sdf
├── CMakeLists.txt
└── package.xml
```

## Dependencies

- ROS 2 (a distribution with `ros_gz` support, e.g. Humble/Iron/Jazzy)
- Gazebo (new Gazebo / `gz-sim`, via `ros_gz_sim` and `ros_gz_bridge`)
- `ros2_control`, `controller_manager`, `diff_drive_controller`, `velocity_controllers`
- `robot_state_publisher`, `joint_state_publisher`, `joint_state_publisher_gui`, `xacro`, `rviz2`
- Python: `rclpy`, `tf_transformations`, `numpy`

## Build & Run

```bash
# from your colcon workspace src/ folder
colcon build --packages-select mobile_robot_sim
source install/setup.bash

# launch the full simulation (Gazebo + controllers + navigation + avoidance + GUI)
ros2 launch mobile_robot_sim mobile_robot_gz.launch.py

# optional: visualize in RViz
ros2 launch mobile_robot_sim display_rviz.launch.py
```

The Start/Stop GUI window controls the mission — press **START** to begin the waypoint loop.

## Key Topics

| Topic | Type | Purpose |
|---|---|---|
| `/diff_drive_controller/cmd_vel` | `TwistStamped` | Drive command (published by both navigation and avoidance nodes) |
| `/diff_drive_controller/odom` | `Odometry` | Wheel odometry feedback |
| `/imu` | `Imu` | Simulated IMU orientation |
| `/scan1`, `/scan2` | `LaserScan` | Dual simulated LiDAR feeds |
| `/screw_controller/commands` | `Float64MultiArray` | Dispenser (screw/auger) velocity command |
| `/robot_active` | `Bool` | Mission start/stop flag from the GUI |
| `/obstacle_active` | `Bool` | Set by the avoidance node while it has control |

## Behavior Walkthrough

1. The GUI publishes `/robot_active = true`, and the robot begins driving toward waypoint 0.
2. `waypoints_control.py` rotates in place, drives straight, and on arrival rotates to the waypoint's target heading.
3. Once aligned, it holds position and runs the screw dispenser for a fixed dwell time, then stops it and reverses a short distance.
4. It moves to the next waypoint and repeats, cycling through the list indefinitely.
5. If `obstacle_avoidance.py` detects something within the safe distance on either LiDAR, it waits briefly to see if the obstacle clears on its own. If not, it takes over `cmd_vel`, turns, moves past the obstacle, checks again, and turns back — then returns control to the navigation node, which resumes from the waypoint it was heading to when interrupted.

## Possible Improvements

- Waypoints are currently hardcoded in `waypoints_control.py`; they could be made configurable (YAML/params) or set live from the GUI.
- Pose estimation combines odometry and IMU with simple heuristics rather than a filter (e.g. an EKF), which would reduce drift on longer runs.
- The GUI currently only starts/stops the mission; it could be extended to show live telemetry (position, current state, dispensing status).

## Author

Ahmed Khaled Alraiany — Mechatronics & Automation Engineering, Ain Shams University 
