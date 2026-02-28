#include "bumperbot_cpp_examples/simple_action_client.hpp"

namespace bumperbot_cpp_examples
{
    SimpleActionClient::SimpleActionClient(const rclcpp::NodeOptions & options)
    :Node("simple_action_client", options)
    {
    }

    void SimpleActionClient::init()
    {
        client_ = rclcpp_action::create_client<bumperbot_msgs::action::Fibonacci>(this, "fibonacci");
        timer_ = create_wall_timer(std::chrono::seconds(1), 
            [this] () {this->timerCallback();});
    }

    void SimpleActionClient::timerCallback()
    {
        timer_->cancel();

        if (!client_->wait_for_action_server())
        {
            RCLCPP_ERROR(get_logger(), "Action server not available after waiting");
            rclcpp::shutdown();
        }

        auto goal_msg = bumperbot_msgs::action::Fibonacci::Goal();
        goal_msg.order = 10;
        RCLCPP_INFO(get_logger(), "Sending goal");

        auto send_goal_options = rclcpp_action::Client<bumperbot_msgs::action::Fibonacci>::SendGoalOptions();
        send_goal_options.goal_response_callback = [this] (const rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::SharedPtr & goal_handle)
            {this->goalCallback(goal_handle);};
        send_goal_options.feedback_callback = [this] (rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::SharedPtr goal_handle,
                const std::shared_ptr<const bumperbot_msgs::action::Fibonacci::Feedback> feedback)
            {this->feedbackCallback(goal_handle, feedback);};
        send_goal_options.result_callback = [this] (const rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::WrappedResult result)
            {this->resultCallback(result);};

        client_->async_send_goal(goal_msg, send_goal_options);
    }

    void SimpleActionClient::goalCallback(const rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::SharedPtr & goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_ERROR(get_logger(), "Goal was rejected by server");
        }
        else
        {
            RCLCPP_INFO(get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    void SimpleActionClient::feedbackCallback(rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::SharedPtr goal_handle,
                const std::shared_ptr<const bumperbot_msgs::action::Fibonacci::Feedback> feedback)
    {
        (void)goal_handle;
        std::stringstream ss;
        ss << "Next number in sequence received: ";

        for(auto number : feedback->partial_sequence)
        {
            ss << number << " ";
        }
        RCLCPP_INFO(get_logger(), ss.str().c_str());
    }

    void SimpleActionClient::resultCallback(const rclcpp_action::ClientGoalHandle<bumperbot_msgs::action::Fibonacci>::WrappedResult result)
    {
        switch ((result.code))
        {
        case rclcpp_action::ResultCode::SUCCEEDED:
            break;
        case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(get_logger(), "Goal was aborted");
            return;
        case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_ERROR(get_logger(), "Goal was canceled");
            return;
        default:
            RCLCPP_ERROR(get_logger(), "Unknown result code");
            return;
        }

        std::stringstream ss;
        ss << "Result received: ";

        for(auto number : result.result->sequence)
        {
            ss << number << " ";
        }
        RCLCPP_INFO(get_logger(), ss.str().c_str());
        rclcpp::shutdown();
    };
}

RCLCPP_COMPONENTS_REGISTER_NODE(bumperbot_cpp_examples::SimpleActionClient)