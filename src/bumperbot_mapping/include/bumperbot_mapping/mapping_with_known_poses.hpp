#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/buffer.hpp>

namespace bumperbot_mapping
{
    struct Pose
    {
        Pose() = default;
        Pose(const int px, const int py) : x(px), y(py) {};
        int x;
        int y;
    };

    unsigned int poseToCell(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info);

    Pose coordinatesToPose(const double px, const double py, const nav_msgs::msg::MapMetaData & map_info     );

    bool poseOnMap(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info);

    std::vector<Pose> bresenham(const Pose & start, const Pose & end);

    class MappingWithKnownPoses : public rclcpp::Node
    {
        public:
            MappingWithKnownPoses(const std::string & name);
            void init();
        private:
            nav_msgs::msg::OccupancyGrid map_;
            
            rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
            rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
            rclcpp::TimerBase::SharedPtr timer_;

            std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};

            void scanCallback(const sensor_msgs::msg::LaserScan & scan);
            void timerCallback();
    };
}