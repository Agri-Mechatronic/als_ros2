# ALS ROS2 - Advanced Localization System for ROS 2

A high-performance particle filter-based localization system for ROS 2, providing automatic global localization capabilities.

## Features

- **Automatic Global Localization**: No initial pose required
- **Robust Particle Filter**: Likelihood field measurement model
- **Failure Detection**: Automatic global relocalization
- **Nav2 Compatible**: Publishes `/amcl_pose` and broadcasts `map→odom` transform
- **QoS Aware**: Proper QoS settings for sensor data

## Building

```bash
cd ~/ros2_ws/src
git clone <repository-url> als_ros2
cd ~/ros2_ws
colcon build --symlink-install --packages-select als_ros2
source install/setup.bash
```

## Usage

### Basic Usage
```bash
ros2 launch als_ros2 mcl.launch.py
```

### With Custom Topics
```bash
ros2 launch als_ros2 mcl.launch.py scan_topic:=/robot/scan map_topic:=/robot/map
```

### As Component
```bash
ros2 run rclcpp_components component_container
ros2 component load /ComponentManager als_ros2 als_ros2::MCLNode
```

## Topics

### Subscriptions
- `/scan` (sensor_msgs/msg/LaserScan): Laser scan data
- `/map` (nav_msgs/msg/OccupancyGrid): Occupancy grid map
- `/odom` (nav_msgs/msg/Odometry): Odometry data

### Publications
- `/amcl_pose` (geometry_msgs/msg/PoseWithCovarianceStamped): Estimated pose
- `/particlecloud` (geometry_msgs/msg/PoseArray): Particle cloud

### Services
- `/global_localization` (std_srvs/srv/Empty): Trigger global relocalization

## Key Parameters

- `num_particles` (int, default: 2000): Number of particles
- `resample_alpha` (double, default: 0.5): Resampling threshold
- `z_hit` (double, default: 0.95): Hit measurement weight
- `sigma_hit` (double, default: 0.2): Hit measurement std dev
- `convergence_max_cov_xy` (double, default: 0.1): Convergence threshold

## Nav2 Integration

1. Disable AMCL in Nav2 launch files
2. Start ALS ROS2: `ros2 launch als_ros2 mcl.launch.py`
3. Verify `/amcl_pose` topic and `map→odom` transform

## Testing

```bash
colcon build --symlink-install --packages-select als_ros2 --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select als_ros2
```

## License

Apache License 2.0
