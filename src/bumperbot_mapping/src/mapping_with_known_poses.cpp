#include "bumperbot_mapping/mapping_with_known_poses.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>

namespace bumperbot_mapping
{

    Pose coordinatesToPose(const double px, const double py, const nav_msgs::msg::MapMetaData & map_info)
    {
        Pose pose;
        pose.x = std::round((px - map_info.origin.position.x) / map_info.resolution);
        pose.y = std::round((py - map_info.origin.position.y) / map_info.resolution);

        return pose;
    }

    bool poseOnMap(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info)
    {
        return (pose.x < static_cast<int>(map_info.width) && pose.x >= 0 &&
                    pose.y < static_cast<int>(map_info.height) && pose.y >= 0);
    }

    unsigned int poseToCell(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info)
    {
        return (map_info.width * pose.y + pose.x);
    }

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
            if (x == end.x && y == end.y)
                break;
            int e2 = 2 * err;
            if (e2 >= dy)
            {
                err += dy;
                x += sx;
            }
            if (e2 <= dx)
            {
                err += dx;
                y += sy;
            }
        }
        return points;
    }

    MappingWithKnownPoses::MappingWithKnownPoses(const std::string & name) : Node(name)
    {
    }

    void MappingWithKnownPoses::init()
    {
        declare_parameter<double>("width", 50.0);
        declare_parameter<double>("height", 50.0);
        declare_parameter<double>("resolution", 0.1);

        double width = get_parameter("width").as_double();
        double height = get_parameter("height").as_double();

        map_.info.resolution = get_parameter("resolution").as_double();
        map_.info.width = std::round(width / map_.info.resolution);
        map_.info.height = std::round(height / map_.info.resolution);
        map_.info.origin.position.x = - std::round(width / 2.0);
        map_.info.origin.position.y = - std::round(height / 2.0);
        map_.header.frame_id = "odom";
        map_.data = std::vector<int8_t>(map_.info.width * map_.info.height, -1);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local());
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(),
            [this] (const sensor_msgs::msg::LaserScan & scan)
            {
                this->scanCallback(scan);
            }
        );
        timer_ = create_wall_timer(std::chrono::seconds(1), [this] ()
        {
            this->timerCallback();
        });
    }

    void MappingWithKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan & scan)
    {
        geometry_msgs::msg::TransformStamped t;

        try{
            t = tf_buffer_->lookupTransform(map_.header.frame_id, scan.header.frame_id, tf2::TimePointZero);
        }
        catch(const tf2::TransformException & exc)
        {
            RCLCPP_ERROR(get_logger(), "TF lookup failed: %s", exc.what());
            return;
        }

        double sensor_x = t.transform.translation.x;
        double sensor_y = t.transform.translation.y;
        double sensor_yaw = tf2::getYaw(t.transform.rotation);

        Pose sensor_p = coordinatesToPose(sensor_x, sensor_y, map_.info);

        if(!poseOnMap(sensor_p, map_.info))
        {
            RCLCPP_ERROR(get_logger(), "The robot is out of the Map");
            return;
        }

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

            std::vector<Pose> ray = bresenham(sensor_p, obstacle_p);

            // Mark all cells along the ray as free (except the last one)
            for (size_t j = 0; j < ray.size() - 1; j++)
            {
                if (poseOnMap(ray[j], map_.info))
                {
                    unsigned int cell = poseToCell(ray[j], map_.info);
                    map_.data.at(cell) = 0;
                }
            }

            // Mark the endpoint as occupied if the ray hit an obstacle
            if (hit_obstacle && poseOnMap(obstacle_p, map_.info))
            {
                unsigned int cell = poseToCell(obstacle_p, map_.info);
                map_.data.at(cell) = 100;
            }
        }
    }

    void MappingWithKnownPoses::timerCallback()
    {
        map_.header.stamp = get_clock()->now();
        map_pub_->publish(map_);
    }
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<bumperbot_mapping::MappingWithKnownPoses>("mapping_with_known_poses");
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}