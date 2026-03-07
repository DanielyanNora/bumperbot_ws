# BumperBot ROS2 Workspace

## Project Overview
A ROS2 (Humble/Jazzy) differential-drive robot workspace for simulation in Gazebo. Educational project covering control, localization, mapping, and navigation.

## Packages (src/)

| Package | Type | Purpose |
|---------|------|---------|
| `bumperbot_description` | Data-only | URDF/xacro, meshes, Gazebo worlds, models, launch files |
| `bumperbot_controller` | C++ | Diff-drive control: simple_controller, noisy_controller, twist_relay |
| `bumperbot_cpp_examples` | C++ | Educational nodes: pub/sub, services, actions, lifecycle, QoS |
| `bumperbot_localization` | C++ | Kalman filter, EKF (robot_localization), IMU republisher |
| `bumperbot_mapping` | C++ | Occupancy grid mapping with known poses |
| `bumperbot_msgs` | IDL | Custom srv (AddTwoInts, GetTransform), action (Fibonacci) |
| `bumperbot_utils` | C++ | safety_stop node (laser-based obstacle detection) |

## Key Architecture

### TF Frame Tree
```
odom → base_footprint → base_link → {wheel_left_link, wheel_right_link, caster_front_link, caster_rear_link, imu_link, laser_link}
```
- `odom → base_footprint`: published by simple_controller
- `odom → base_footprint_noisy`: published by noisy_controller
- Static frames: published by robot_state_publisher from URDF

### Topic Flow (Control)
```
twist_mux (joy_vel|key_vel|controller_vel) → cmd_vel_unstamped → twist_relay → cmd_vel → simple_controller → wheel commands
```

### Sensor Topics
- `/scan` (LaserScan) — bridged from Gazebo via ros_gz_bridge, **BEST_EFFORT QoS**
- `/imu` (Imu) — bridged from Gazebo, republished to `/imu/out`
- `/clock` (Clock) — bridged from Gazebo for sim time

### Key Parameters
- Wheel radius: 0.033m, Wheel separation: 0.17m
- Map default: 50x50m, 0.1m resolution

## Build & Run
```bash
# Build all
colcon build

# Build single package
colcon build --packages-select <package_name>

# Source after build
source install/setup.bash

# Launch Gazebo + robot
ros2 launch bumperbot_description gazebo.launch.py world_name:=small_house

# Launch controllers
ros2 launch bumperbot_controller controller.launch.py

# Keyboard teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/key_vel

# Mapping
ros2 run bumperbot_mapping mapping_with_known_poses --ros-args -p use_sim_time:=true
```

## Important Conventions
- Gazebo sensor topics use **BEST_EFFORT** QoS — subscribers must use `rclcpp::SensorDataQoS()`
- Simulation requires `use_sim_time: true` on all nodes
- The ros_gz_bridge only bridges `/clock`, `/imu`, `/scan` — TF comes from ROS2 nodes
- twist_mux arbitrates velocity commands by priority: joystick(99) > keyboard(90) > controller(10)

## Known Quirks
- Class `MappingWihtKnownPoses` has typo in name ("Wiht" → "With")
- Launch file `local_lacalization.launch.py` has typo ("lacalization" → "localization")
- noisy_controller publishes odom with child_frame `base_footprint_ekf` but TF with `base_footprint_noisy` (intentional for EKF comparison)
