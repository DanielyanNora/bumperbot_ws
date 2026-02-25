#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/string.hpp>

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class SimpleLifecycleNode : public rclcpp_lifecycle::LifecycleNode
{
    public:
        explicit SimpleLifecycleNode(const std::string & node_name, bool intra_process_comms = false);
        void init();

        CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
        CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
        CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
        CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;



    private:
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;

        void msgCallback(const std_msgs::msg::String & msg);


};