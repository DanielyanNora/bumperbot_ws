#include "bumperbot_cpp_examples/simple_action_server.hpp"

namespace bumperbot_cpp_examples
{

SimpleActionServer::SimpleActionServer(const rclcpp::NodeOptions & options)
: Node("simple_action_server", options)
{
}

void SimpleActionServer::init()
{
    RCLCPP_INFO(get_logger(), "Starting the Server");
    action_server_ = rclcpp_action::create_server<bumperbot_msgs::action::Fibonacci>(
        this, "fibonacci",
        [this](const rclcpp_action::GoalUUID & uuid,
               std::shared_ptr<const bumperbot_msgs::action::Fibonacci::Goal> goal)
            { return goalCallback(uuid, goal); },
        [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
            { return cancelCallback(goal_handle); },
        [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
            { acceptedCallback(goal_handle); });
}

rclcpp_action::GoalResponse SimpleActionServer::goalCallback(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const bumperbot_msgs::action::Fibonacci::Goal> goal)
{
    RCLCPP_INFO(get_logger(), "Received goal request with order %d", goal->order);
    (void)uuid;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SimpleActionServer::cancelCallback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
{
    RCLCPP_INFO(get_logger(), "Received request to cancel goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void SimpleActionServer::acceptedCallback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
{
    std::thread{std::bind(&SimpleActionServer::execute, this, _1), goal_handle}.detach();
}

void SimpleActionServer::execute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
{
    RCLCPP_INFO(get_logger(), "Executing goal");
    rclcpp::Rate loop_rate(1);
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<bumperbot_msgs::action::Fibonacci::Feedback>();
    auto & sequence = feedback->partial_sequence;
    sequence.push_back(0);
    sequence.push_back(1);
    auto result = std::make_shared<bumperbot_msgs::action::Fibonacci::Result>();

    for (int i = 1; (i < goal->order) && rclcpp::ok(); ++i)
    {
        if (goal_handle->is_canceling())
        {
            result->sequence = sequence;
            goal_handle->canceled(result);
            RCLCPP_INFO(get_logger(), "Goal canceled");
            return;
        }
        sequence.push_back(sequence[i] + sequence[i - 1]);
        goal_handle->publish_feedback(feedback);
        RCLCPP_INFO(get_logger(), "Publish feedback");
        loop_rate.sleep();
    }

    if (rclcpp::ok())
    {
        result->sequence = sequence;
        goal_handle->succeed(result);
        RCLCPP_INFO(get_logger(), "Goal succeeded");
    }
}

}  // namespace bumperbot_cpp_examples

RCLCPP_COMPONENTS_REGISTER_NODE(bumperbot_cpp_examples::SimpleActionServer)