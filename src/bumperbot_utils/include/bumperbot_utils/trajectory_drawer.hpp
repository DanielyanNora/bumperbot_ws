#pragma once
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>


class TrajectoryDrawer : public rclcpp::Node
{
    public:
        TrajectoryDrawer();
        void init();

    private:
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
        nav_msgs::msg::Path trajectory_;

        void odometryCallback(const nav_msgs::msg::Odometry & msg);
};