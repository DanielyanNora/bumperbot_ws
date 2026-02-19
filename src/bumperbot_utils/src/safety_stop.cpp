#include "bumperbot_utils/safety_stop.hpp"

SafetyStop::SafetyStop() : Node("safety_stop_node") {}

void SafetyStop::init()
{
    declare_parameter<double>("danger_distance", 0.2);
    declare_parameter<std::string>("scan_topic", "scan");
    declare_parameter<std::string>("safety_stop_topic", "safety_stop");
    danger_distance_ = get_parameter("danger_distance").as_double();
    std::string scan_topic = get_parameter("scan_topic").as_string();
    std::string safety_stop_topic = get_parameter("safety_stop_topic").as_string();

    laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, 10, 
       [this] (const sensor_msgs::msg::LaserScan & msg) 
                {
                    this->laserCallback(msg);
                });
    safety_stop_pub_ = create_publisher<std_msgs::msg::Bool>(safety_stop_topic, 10);
}

void SafetyStop::laserCallback(const sensor_msgs::msg::LaserScan & msg)
{
    state_ = FREE;
    for (const auto & range : msg.ranges)
    {
        if(!std::isinf(range) && range <= danger_distance_)
        {
            state_ = DANGER;
            break;
        }
    }

    std_msgs::msg::Bool is_safety_stop;
    if (state_ == State::DANGER)
        is_safety_stop.data = true;
    else if (state_ == State::FREE)
        is_safety_stop.data = false;

    safety_stop_pub_->publish(is_safety_stop);
}

int main (int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SafetyStop>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}