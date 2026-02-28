#include "bumperbot_cpp_examples/simple_qos_subscriber.hpp"

SimpleQosSubscriber::SimpleQosSubscriber() : Node("simple_qos_subscriber"), qos_profile_sub_{10}
{

}

void SimpleQosSubscriber::init()
{
    declare_parameter<std::string>("reliability", "system_default");
    declare_parameter<std::string>("durability", "system_default");

    const auto reliability = get_parameter("reliability").as_string();
    const auto durability = get_parameter("durability").as_string();

    if(reliability == "best_effort")
    {
        qos_profile_sub_.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
        RCLCPP_INFO(get_logger(), "[Reliability]: Best Effort");
    }
    else if(reliability == "reliable")
    {
        qos_profile_sub_.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
        RCLCPP_INFO(get_logger(), "[Reliability]: Reliable");
    }
    else if(reliability == "system_default")
    {
        qos_profile_sub_.reliability(RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT);
        RCLCPP_INFO(get_logger(), "[Reliability]: System Default");
    }
    else{
        RCLCPP_ERROR_STREAM(get_logger(), "Selected Reliability QoS: " << reliability << " doesn't exist!");
        return;
    }

    if(durability == "volatile")
    {
        qos_profile_sub_.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
        RCLCPP_INFO(get_logger(), "[Durability]: Volatile");
    }
    else if(durability == "transient_local")
    {
        qos_profile_sub_.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
        RCLCPP_INFO(get_logger(), "[Durability]: Transient Local");
    }
    else if(durability == "system_default")
    {
        qos_profile_sub_.durability(RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT);
        RCLCPP_INFO(get_logger(), "[Durability]: System Default");
    }
    else{
        RCLCPP_ERROR_STREAM(get_logger(), "Selected Durability QoS: " << durability << " doesn't exist!");
        return;
    }

    sub_ = create_subscription<std_msgs::msg::String>(
        "chatter", qos_profile_sub_, [this] (const std_msgs::msg::String &msg)
        {
            this->msgCallback(msg);
        }
    );
}

void SimpleQosSubscriber::msgCallback(const std_msgs::msg::String &msg) const
{
    RCLCPP_INFO_STREAM(this->get_logger(), "I heard: " << msg.data.c_str());
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimpleQosSubscriber>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}