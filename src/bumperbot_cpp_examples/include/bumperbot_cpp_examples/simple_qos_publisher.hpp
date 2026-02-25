#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class SimpleQosPublisher : public rclcpp::Node
{
    public:
        SimpleQosPublisher();
        void init();

    private:
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::QoS qos_profile_pub_;
        
        unsigned int counter_;

        void timerCallback();
};