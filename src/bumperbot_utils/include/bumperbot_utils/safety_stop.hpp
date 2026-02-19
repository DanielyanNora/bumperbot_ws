#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>

#include <cmath>

class SafetyStop : public rclcpp::Node
{
    public:
        SafetyStop();
        void init();

    private:

        enum State
        {
            FREE = 0,
            WARNING = 1,
            DANGER = 2
        };

        State state_;
        double danger_distance_;

        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_stop_pub_;

        void laserCallback(const sensor_msgs::msg::LaserScan & msg);
};
