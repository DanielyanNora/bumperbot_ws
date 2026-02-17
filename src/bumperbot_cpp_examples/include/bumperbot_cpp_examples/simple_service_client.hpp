#pragma once

#include <rclcpp/rclcpp.hpp>
#include <bumperbot_msgs/srv/add_two_ints.hpp>

class SimpleServiceClient : public rclcpp::Node
{
    public:
        SimpleServiceClient(int a, int b);
        void init();

    private:
        rclcpp::Client<bumperbot_msgs::srv::AddTwoInts>::SharedPtr client_;
        bumperbot_msgs::srv::AddTwoInts::Request::SharedPtr request_;

        void responseCallback(rclcpp::Client<bumperbot_msgs::srv::AddTwoInts>::SharedFuture future);

};