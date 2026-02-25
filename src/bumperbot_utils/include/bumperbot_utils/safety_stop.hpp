#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <twist_mux_msgs/action/joy_turbo.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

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

        State state_, prev_state_;
        double danger_distance_, warning_distance_;
        bool is_first_msg_;

        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_stop_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr zones_pub_;

        visualization_msgs::msg::MarkerArray zones_;

        rclcpp_action::Client<twist_mux_msgs::action::JoyTurbo>::SharedPtr decrease_speed_client_;
        rclcpp_action::Client<twist_mux_msgs::action::JoyTurbo>::SharedPtr increase_speed_client_;

        void laserCallback(const sensor_msgs::msg::LaserScan & msg);
        void initMarkers();
};
