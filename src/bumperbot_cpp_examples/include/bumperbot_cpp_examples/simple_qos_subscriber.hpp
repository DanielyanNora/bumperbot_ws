#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>


class SimpleQosSubscriber : public rclcpp::Node
{
    public:
        SimpleQosSubscriber();
        void init();

    private:
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
        rclcpp::QoS qos_profile_sub_;

        void msgCallback(const std_msgs::msg::String &msg) const;
};