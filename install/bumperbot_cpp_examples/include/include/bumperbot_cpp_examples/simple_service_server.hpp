#pragma once

#include <rclcpp/rclcpp.hpp>
#include <bumperbot_msgs/srv/add_two_ints.hpp>

class SimpleServiceServer : public rclcpp::Node
{
    public:
        SimpleServiceServer();
        void init();

    private:
        rclcpp::Service<bumperbot_msgs::srv::AddTwoInts>::SharedPtr service_;

        void serviceCallback(std::shared_ptr<bumperbot_msgs::srv::AddTwoInts::Request> req,
                            std::shared_ptr<bumperbot_msgs::srv::AddTwoInts::Response> res);

};