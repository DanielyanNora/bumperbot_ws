#include <rclcpp/rclcpp.hpp>
#include "bumperbot_cpp_examples/simple_action_client.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<bumperbot_cpp_examples::SimpleActionClient>(options);
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
