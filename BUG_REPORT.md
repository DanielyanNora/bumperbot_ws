# BumperBot Bug Report

## CRITICAL BUGS

### 1. Kalman Filter Wrong Measurement Update Math
**File:** `src/bumperbot_localization/src/kalman_filter.cpp:61`
**Status:** FIXED

**Wrong:**
```cpp
mean_ = (measurement_variance_ * mean_ * variance_ * imu_angular_z_) / (variance_ + measurement_variance_);
```

**Fixed:**
```cpp
mean_ = (measurement_variance_ * mean_ + variance_ * imu_angular_z_) / (variance_ + measurement_variance_);
```

**Explanation:** The standard Kalman measurement update is a weighted average of the prior mean and the measurement. The original code multiplied all four terms together, producing completely wrong estimates.

---

### 2. Mapping Ignores Laser Scan Data
**File:** `src/bumperbot_mapping/src/mapping_with_known_poses.cpp:65-87`
**Status:** FIXED

**Wrong:**
```cpp
void MappingWihtKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan & scan)
{
    // ... TF lookup ...
    Pose robot_p = coordinatesToPose(t.transform.translation.x, t.transform.translation.y, map_.info);
    // ... bounds check ...
    unsigned int robot_cell = poseToCell(robot_p, map_.info);
    map_.data.at(robot_cell) = 100;  // Only marks ONE cell — the robot's own position
}
```

**Fixed:**
```cpp
void MappingWihtKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan & scan)
{
    // ... TF lookup ...
    double sensor_x = t.transform.translation.x;
    double sensor_y = t.transform.translation.y;
    double sensor_yaw = tf2::getYaw(t.transform.rotation);
    Pose sensor_p = coordinatesToPose(sensor_x, sensor_y, map_.info);
    // ... bounds check ...

    for (size_t i = 0; i < scan.ranges.size(); i++)
    {
        double range = scan.ranges[i];
        if (std::isinf(range) || std::isnan(range))
            continue;

        bool hit_obstacle = (range < scan.range_max);
        double angle = scan.angle_min + i * scan.angle_increment + sensor_yaw;
        double obstacle_x = sensor_x + range * std::cos(angle);
        double obstacle_y = sensor_y + range * std::sin(angle);
        Pose obstacle_p = coordinatesToPose(obstacle_x, obstacle_y, map_.info);

        // Bresenham ray trace from sensor to endpoint
        std::vector<Pose> ray = bresenham(sensor_p, obstacle_p);

        // Mark cells along ray as free
        for (size_t j = 0; j < ray.size() - 1; j++)
        {
            if (poseOnMap(ray[j], map_.info))
            {
                unsigned int cell = poseToCell(ray[j], map_.info);
                map_.data.at(cell) = 0;
            }
        }

        // Mark endpoint as occupied if ray hit an obstacle
        if (hit_obstacle && poseOnMap(obstacle_p, map_.info))
        {
            unsigned int cell = poseToCell(obstacle_p, map_.info);
            map_.data.at(cell) = 100;
        }
    }
}
```

Also added Bresenham line algorithm to header and source:
```cpp
std::vector<Pose> bresenham(const Pose & start, const Pose & end)
{
    std::vector<Pose> points;
    int dx = std::abs(end.x - start.x);
    int dy = -std::abs(end.y - start.y);
    int sx = (start.x < end.x) ? 1 : -1;
    int sy = (start.y < end.y) ? 1 : -1;
    int err = dx + dy;
    int x = start.x;
    int y = start.y;

    while (true)
    {
        points.push_back(Pose(x, y));
        if (x == end.x && y == end.y) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
    }
    return points;
}
```

**Explanation:** The original callback only marked the robot's own cell as occupied (100) and completely ignored all laser scan range data. The fix iterates every scan ray, traces from sensor to endpoint using Bresenham, marks intermediate cells as free (0), and marks the endpoint as occupied (100) if the ray hit an obstacle.

---

### 3. Comma Operator Bug in Odometry Motion Model
**File:** `src/bumperbot_localization/src/odometry_motion_model.cpp:98`
**Status:** FIXED

**Wrong:**
```cpp
delta_rot1 = angle_diff((odom_y_increment, odom_x_increment), yaw);
```

**Fixed:**
```cpp
delta_rot1 = angle_diff(atan2(odom_y_increment, odom_x_increment), yaw);
```

**Explanation:** The C++ comma operator `(a, b)` discards `a` and returns `b`. So `(odom_y_increment, odom_x_increment)` just evaluates to `odom_x_increment`, completely losing the y-component. The correct call is `atan2(y, x)` to compute the heading angle.

---

### 4. Wrong Pi Constant in Turtlesim Kinematics
**File:** `src/bumperbot_cpp_examples/src/simple_turtlesim_kinematics.cpp:26`
**Status:** FIXED

**Wrong:**
```cpp
float theta_deg = 180 * theta_rad / 3.24;
```

**Fixed:**
```cpp
float theta_deg = 180.0f * theta_rad / M_PI;
```

**Explanation:** Pi is 3.14159..., not 3.24. Using 3.24 gives ~3% error in all degree conversions.

---

### 5. Missing Break in Action Client Switch Statement
**File:** `src/bumperbot_cpp_examples/src/simple_action_client.cpp:78-80`
**Status:** FIXED

**Wrong:**
```cpp
case rclcpp_action::ResultCode::CANCELED:
    RCLCPP_ERROR(get_logger(), "Goal was aborted");   // wrong message too
default:
    RCLCPP_ERROR(get_logger(), "Unknown result code");
    return;
```

**Fixed:**
```cpp
case rclcpp_action::ResultCode::CANCELED:
    RCLCPP_ERROR(get_logger(), "Goal was canceled");
    return;
default:
    RCLCPP_ERROR(get_logger(), "Unknown result code");
    return;
```

**Explanation:** Missing `return`/`break` caused CANCELED to fall through to default. Also fixed the error message from "aborted" to "canceled".

---

## HIGH SEVERITY BUGS

### 6. Scan Subscription QoS Mismatch
**File:** `src/bumperbot_mapping/src/mapping_with_known_poses.cpp:53`
**Status:** FIXED

**Wrong:**
```cpp
scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", 10, ...);
```

**Fixed:**
```cpp
scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(), ...);
```

**Explanation:** Gazebo ros_gz_bridge publishes sensor data with BEST_EFFORT QoS. A RELIABLE subscriber (default when passing int) will never receive messages from a BEST_EFFORT publisher.

---

### 7. Noisy Controller Frame ID Mismatch
**File:** `src/bumperbot_controller/src/noisy_controller.cpp:39,47`
**Status:** FIXED

**Wrong:**
```cpp
odom_msg_.child_frame_id = "base_footprint_ekf";       // line 39
transform_stamped_.child_frame_id = "base_footprint_noisy";  // line 47
```

**Fixed:**
```cpp
odom_msg_.child_frame_id = "base_footprint_noisy";     // now consistent with TF
transform_stamped_.child_frame_id = "base_footprint_noisy";
```

**Explanation:** The odometry message and TF broadcast must use the same child frame ID. Any node looking for TF `base_footprint_ekf` won't find it since TF only has `base_footprint_noisy`.

---

### 8. Uninitialized Odometry Covariance
**Files:** `src/bumperbot_controller/src/simple_controller.cpp`, `src/bumperbot_controller/src/noisy_controller.cpp`
**Status:** FIXED

**Wrong:**
```cpp
// covariance arrays never initialized — garbage values sent to EKF/Nav2
odom_msg_.header.frame_id = "odom";
odom_msg_.child_frame_id = "base_footprint";
```

**Fixed:**
```cpp
odom_msg_.header.frame_id = "odom";
odom_msg_.child_frame_id = "base_footprint";
odom_msg_.pose.covariance.fill(0.0);
odom_msg_.twist.covariance.fill(0.0);
```

**Explanation:** `pose.covariance` and `twist.covariance` are 36-element arrays. Without initialization they contain garbage values, causing EKF and Nav2 to produce incorrect filtered estimates.

---

### 9. Division by Zero in Odometry Calculation
**Files:** `src/bumperbot_controller/src/simple_controller.cpp:83-84`, `src/bumperbot_controller/src/noisy_controller.cpp:69-70`
**Status:** FIXED

**Wrong:**
```cpp
double fi_left = dp_left / dt.seconds();
double fi_right = dp_right / dt.seconds();
```

**Fixed:**
```cpp
if (dt.seconds() < 1e-9) return;
double fi_left = dp_left / dt.seconds();
double fi_right = dp_right / dt.seconds();
```

**Explanation:** If two callbacks fire with the same timestamp (possible in simulation), `dt.seconds()` is zero, causing division by zero and producing NaN velocities.

---

### 10. Odometry Motion Model Not Compiled
**File:** `src/bumperbot_localization/CMakeLists.txt`
**Status:** FIXED

**Wrong:**
```cmake
# odometry_motion_model missing entirely
add_executable(kalman_filter src/kalman_filter.cpp)
add_executable(imu_republisher src/imu_republisher.cpp)
```

**Fixed:**
```cmake
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_executable(kalman_filter src/kalman_filter.cpp)
add_executable(imu_republisher src/imu_republisher.cpp)
add_executable(odometry_motion_model src/odometry_motion_model.cpp)
ament_target_dependencies(odometry_motion_model rclcpp nav_msgs geometry_msgs tf2)

install(TARGETS
  kalman_filter
  imu_republisher
  odometry_motion_model
  DESTINATION lib/${PROJECT_NAME}
)
```

---

### 11. Dead Code in Odometry Motion Model
**File:** `src/bumperbot_localization/src/odometry_motion_model.cpp:107-112`
**Status:** FIXED

**Wrong:**
```cpp
std::normal_distribution<double> rot1_noise(0.0, rot1_variance);
std::normal_distribution<double> transl_noise(0.0, transl_variance);
std::normal_distribution<double> rot2_noise(0.0, rot2_variance);
// function ends here — no samples generated, no publishing
```

**Fixed:**
```cpp
std::normal_distribution<double> rot1_noise(0.0, rot1_variance);
std::normal_distribution<double> transl_noise(0.0, transl_variance);
std::normal_distribution<double> rot2_noise(0.0, rot2_variance);

for (auto & sample_pose : samples_.poses)
{
    double noisy_rot1   = delta_rot1   - rot1_noise(noise_generator);
    double noisy_transl = delta_transl - transl_noise(noise_generator);
    double noisy_rot2   = delta_rot2   - rot2_noise(noise_generator);

    sample_pose.position.x += noisy_transl * std::cos(last_odom_theta_ + noisy_rot1);
    sample_pose.position.y += noisy_transl * std::sin(last_odom_theta_ + noisy_rot1);

    tf2::Quaternion q;
    double sample_yaw = tf2::getYaw(sample_pose.orientation);
    q.setRPY(0.0, 0.0, sample_yaw + noisy_rot1 + noisy_rot2);
    sample_pose.orientation.x = q.x();
    sample_pose.orientation.y = q.y();
    sample_pose.orientation.z = q.z();
    sample_pose.orientation.w = q.w();
}

last_odom_x_ = odom.pose.pose.position.x;
last_odom_y_ = odom.pose.pose.position.y;
last_odom_theta_ = yaw;

samples_.header.stamp = odom.header.stamp;
pose_array_pub_->publish(samples_);
```

**Explanation:** The noise distributions were created but never used. Added the sampling loop to apply the odometry motion model to each particle and publish the resulting pose array.

---

## MEDIUM SEVERITY BUGS

### 12. Missing use_sim_time Parameter
**Files:** Multiple nodes and launch files
**Status:** FIXED

- `controller.launch.py` — added `use_sim_time` launch argument (default `true`), passed to twist_mux and controller nodes
- `local_localization.launch.py` — added `use_sim_time` argument, passed to all three nodes
- C++ nodes (`simple_controller`, `noisy_controller`, `imu_republisher`) — ROS2 applies `use_sim_time` automatically when passed as a parameter at launch; no source changes needed

---

### 13. Joy Config Typos
**File:** `src/bumperbot_controller/config/joy_config.yaml:5,7`
**Status:** FIXED

**Wrong:**
```yaml
deadzon: 0.5
sticky_butttons: false
```

**Fixed:**
```yaml
deadzone: 0.5
sticky_buttons: false
```

**Explanation:** ROS2 joy_node silently ignores unknown parameters, so these settings had no effect.

---

### 14. Package.xml Dependency Typos
**File:** `src/bumperbot_description/package.xml:13,17`
**Status:** FIXED

**Wrong:**
```xml
<exec_depend>joint_state_pulisher_gui</exec_depend>
<exec_depend>ros_gz_bidge</exec_depend>
```

**Fixed:**
```xml
<exec_depend>joint_state_publisher_gui</exec_depend>
<exec_depend>ros_gz_bridge</exec_depend>
```

---

### 15. Parameter Name Typo
**File:** `src/bumperbot_cpp_examples/src/simple_parameter.cpp:30`
**Status:** FIXED

**Wrong:**
```cpp
if (param.get_name() == "simple_int _param" && ...
```

**Fixed:**
```cpp
if (param.get_name() == "simple_int_param" && ...
```

**Explanation:** Extra space in the string caused the parameter change callback to never match `simple_int_param`.

---

### 16. Wrong Node Name in Odometry Motion Model
**File:** `src/bumperbot_localization/src/odometry_motion_model.cpp:117`
**Status:** FIXED

**Wrong:**
```cpp
auto node = std::make_shared<OdometryMotionModel>("kalman_filter");
```

**Fixed:**
```cpp
auto node = std::make_shared<OdometryMotionModel>("odometry_motion_model");
```

---

### 17. Safety Stop Missing Marker Timestamps
**File:** `src/bumperbot_utils/src/safety_stop.cpp:115-122`
**Status:** FIXED

**Wrong:**
```cpp
if(is_first_msg_)
{
    for(auto & zone : zones_.markers)
    {
        zone.header.frame_id = msg.header.frame_id;
    }
    is_first_msg_ = false;
}
zones_pub_->publish(zones_);
```

**Fixed:**
```cpp
if(is_first_msg_)
{
    for(auto & zone : zones_.markers)
    {
        zone.header.frame_id = msg.header.frame_id;
    }
    is_first_msg_ = false;
}
for(auto & zone : zones_.markers)
{
    zone.header.stamp = now();
}
zones_pub_->publish(zones_);
```

**Explanation:** Markers with no timestamp are rejected or displayed incorrectly by RViz2. Stamp must be updated on every publish.

---

### 18. IMU Republisher Race Condition
**File:** `src/bumperbot_localization/src/imu_republisher.cpp`
**Status:** FIXED

**Wrong:**
```cpp
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;  // global pointer

void imuCallback(const sensor_msgs::msg::Imu & imu)
{
    // uses imu_pub before it's guaranteed to be initialized
    imu_pub->publish(new_imu);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc,argv);
    auto node = rclcpp::Node::make_shared("imu_republisher_node");
    rclcpp::sleep_for(1s);  // arbitrary sleep as workaround
    imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("imu_ekf", 10);
    auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>("imu/out", 10, imuCallback);
    // ...
}
```

**Fixed:** Rewritten as a proper node class so publisher is always initialized before the subscription callback can fire:
```cpp
class ImuRepublisher : public rclcpp::Node
{
public:
    ImuRepublisher() : Node("imu_republisher_node")
    {
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu_ekf", 10);
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("imu/out", 10,
            [this](const sensor_msgs::msg::Imu & imu) {
                sensor_msgs::msg::Imu new_imu = imu;
                new_imu.header.frame_id = "base_footprint_ekf";
                imu_pub_->publish(new_imu);
            });
    }
private:
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};
```

**Explanation:** The global pointer could be used by the callback before `main()` assigns it, causing a null pointer dereference. The `sleep_for(1s)` was an unreliable workaround. A proper node class guarantees the publisher exists before any callbacks can fire.

---

### 19. Missing nav_msgs Dependency in bumperbot_utils
**File:** `src/bumperbot_utils/package.xml`
**Status:** FIXED

Added `nav_msgs` and `geometry_msgs` to both `package.xml` and `CMakeLists.txt`.

---

### 20. Trajectory Drawer Not Built and Empty
**File:** `src/bumperbot_utils/CMakeLists.txt`, `src/bumperbot_utils/src/trajectory_drawer.cpp`
**Status:** FIXED

**Wrong:**
```cpp
// trajectory_drawer.cpp
void TrajectoryDrawer::init()
{
    // empty
}
// no main()
```

**Fixed:** Implemented `init()` to subscribe to odometry and publish path, added `odometryCallback()` that appends each pose to the path, added `main()`. Also added `trajectory_drawer` executable to `CMakeLists.txt` with correct dependencies.

---

## LOW / COSMETIC BUGS

### 21. Class Name Typo
**File:** `src/bumperbot_mapping/include/bumperbot_mapping/mapping_with_known_poses.hpp:26`
**Status:** FIXED
`MappingWihtKnownPoses` → `MappingWithKnownPoses` (replaced in both header and source)

---

### 22. Launch File Name Typo
**File:** `src/bumperbot_localization/launch/`
**Status:** FIXED
Renamed `local_lacalization.launch.py` → `local_localization.launch.py`

---

### 23. Variable Name Typo
**File:** `src/bumperbot_controller/src/noisy_controller.cpp:58`
**Status:** FIXED
`wheel_ecoder_right` → `wheel_encoder_right`

---

### 24. Log Message Typos
**Status:** FIXED

| File | Wrong | Fixed |
|------|-------|-------|
| `simple_qos_publisher.cpp:48` | `"Trancient Local"` | `"Transient Local"` |
| `simple_qos_subscriber.cpp:3` | node name `"simpel_qos_subscriber"` | `"simple_qos_subscriber"` |
| `simple_qos_subscriber.cpp:44` | `"Trancient Local"` | `"Transient Local"` |
| `simple_action_client.cpp:60` | `"recieved"` | `"received"` |
| `simple_service_server.cpp:23` | `"Recieved"` | `"Received"` |
| `simple_lifecycle_node.cpp:52` | `"LIfecycle"` | `"Lifecycle"` |
| `odometry_motion_model.cpp:62` | `"nomber"` | `"number"` |

---

### 25. TODO Placeholders in package.xml
**Status:** NOT YET FIXED
Multiple `package.xml` files still have `TODO: Package description` and `TODO: License declaration`.
