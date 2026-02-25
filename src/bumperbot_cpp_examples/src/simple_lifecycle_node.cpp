#include "bumperbot_cpp_examples/simple_lifecycle_node.hpp"

#include <memory>

SimpleLifecycleNode::SimpleLifecycleNode(const std::string & node_name, bool intra_process_comms)
    :rclcpp_lifecycle::LifecycleNode(node_name, rclcpp::NodeOptions().use_intra_process_comms(intra_process_comms))
{

}

SimpleLifecycleNode::CallbackReturn SimpleLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(get_logger(), "Lifecycle Node on_configure() called");
    return CallbackReturn::SUCCESS;
}

SimpleLifecycleNode::CallbackReturn SimpleLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
    sub_.reset();
    RCLCPP_INFO(get_logger(), "Lifecycle Node on_shutdown() called");
    return CallbackReturn::SUCCESS;
}

SimpleLifecycleNode::CallbackReturn SimpleLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
    sub_.reset();
    RCLCPP_INFO(get_logger(), "Lifecycle Node on_cleanup() called");
    return CallbackReturn::SUCCESS;
}

SimpleLifecycleNode::CallbackReturn SimpleLifecycleNode::on_activate(const rclcpp_lifecycle::State &state)
{
    LifecycleNode::on_activate(state);
    sub_ = create_subscription<std_msgs::msg::String>("chatter", 10, [this](const std_msgs::msg::String & msg)
        {
            this->msgCallback(msg);
        });
    RCLCPP_INFO(get_logger(), "Lifecycle Node on_activate() called");
    return CallbackReturn::SUCCESS;
}

SimpleLifecycleNode::CallbackReturn SimpleLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &state)
{
    LifecycleNode::on_deactivate(state);
    sub_.reset();
    RCLCPP_INFO(get_logger(), "Lifecycle Node on_deactivate() called");
    return CallbackReturn::SUCCESS;
}

void SimpleLifecycleNode::msgCallback(const std_msgs::msg::String & msg)
{
    RCLCPP_INFO_STREAM(get_logger(), "LIfecycle node heard: " << msg.data.c_str());
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor ste;
    std::shared_ptr<SimpleLifecycleNode> simple_lifecycle_node = std::make_shared<SimpleLifecycleNode>("simple_lifecycle_node");
    ste.add_node(simple_lifecycle_node->get_node_base_interface());
    ste.spin();
    rclcpp::shutdown();

    return 0;
}