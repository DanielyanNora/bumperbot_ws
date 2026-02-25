#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "bumperbot_msgs/action/fibonacci.hpp"

namespace bumperbot_cpp_examples
{
    class SimpleActionClient : public rclcpp::Node
    {
        public:
            explicit SimpleActionClient(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
            void init();

        private:
            rclcpp_action::Client<bumperbot_msgs::action::Fibonacci>::SharedPtr client_;
            rclcpp::TimerBase::SharedPtr timer_;

            void timerCallback();
            void goalCallback(const rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::SharedPtr & goal_handle);
            void feedbackCallback(rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::SharedPtr goal_handle,
                const std::shared_ptr<const bumperbot_msgs::action::Fibonacci::Feedback> feedback);
            void resultCallback(const rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::WrappedResult result);
    };
}