#include "bumperbot_utils/safety_stop.hpp"

SafetyStop::SafetyStop() : Node("safety_stop_node"), state_(FREE), prev_state_(FREE), is_first_msg_{true} {}

void SafetyStop::init()
{
    declare_parameter<double>("danger_distance", 0.2);
    declare_parameter<double>("warning_distance", 0.6);
    declare_parameter<std::string>("scan_topic", "scan");
    declare_parameter<std::string>("safety_stop_topic", "safety_stop");

    danger_distance_ = get_parameter("danger_distance").as_double();
    warning_distance_ = get_parameter("warning_distance").as_double();
    
    std::string scan_topic = get_parameter("scan_topic").as_string();
    std::string safety_stop_topic = get_parameter("safety_stop_topic").as_string();

    laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, 10, 
       [this] (const sensor_msgs::msg::LaserScan & msg) 
                {
                    this->laserCallback(msg);
                });
    safety_stop_pub_ = create_publisher<std_msgs::msg::Bool>(safety_stop_topic, 10);
    zones_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("zones", 10);

    decrease_speed_client_ = rclcpp_action::create_client<twist_mux_msgs::action::JoyTurbo>(this, "joy_turbo_decrease");
    increase_speed_client_ = rclcpp_action::create_client<twist_mux_msgs::action::JoyTurbo>(this, "joy_turbo_increase");

    initMarkers();
}

void SafetyStop::initMarkers()
{
    visualization_msgs::msg::Marker warning_zone;
    warning_zone.id = 0;
    warning_zone.action = visualization_msgs::msg::Marker::ADD;
    warning_zone.type = visualization_msgs::msg::Marker::CYLINDER;
    warning_zone.scale.z = 0.001;
    warning_zone.scale.x = warning_distance_ * 2;
    warning_zone.scale.y = warning_distance_ * 2;
    warning_zone.color.r = 1.0;
    warning_zone.color.g = 0.984;
    warning_zone.color.b = 0.0;
    warning_zone.color.a = 0.5;
    zones_.markers.push_back(warning_zone);

    visualization_msgs::msg::Marker danger_zone;
    danger_zone.id = 1;
    danger_zone.action = visualization_msgs::msg::Marker::ADD;
    danger_zone.type = visualization_msgs::msg::Marker::CYLINDER;
    danger_zone.scale.z = 0.001;
    danger_zone.scale.x = danger_distance_ * 2;
    danger_zone.scale.y = danger_distance_ * 2;
    danger_zone.color.r = 1.0;
    danger_zone.color.g = 0.0;
    danger_zone.color.b = 0.0;
    danger_zone.color.a = 0.5;
    zones_.markers.push_back(danger_zone);
}

void SafetyStop::laserCallback(const sensor_msgs::msg::LaserScan & msg)
{
    state_ = FREE;
    for (const auto & range : msg.ranges)
    {
        if(std::isinf(range) || std::isnan(range) || range < msg.range_min || range > msg.range_max)
        {
            continue;
        }

        if(range <= warning_distance_)
        {
            state_ = WARNING;

            if(range <= danger_distance_)
            {
                state_ = DANGER;
                break;
            }
        }
    }

    std_msgs::msg::Bool is_safety_stop;

    if(state_ == State::WARNING)
    {
        is_safety_stop.data = false;
        zones_.markers.at(0).color.a = 1.0;
        zones_.markers.at(1).color.a = 0.5;
        if(state_ != prev_state_ && decrease_speed_client_->action_server_is_ready())
        {
            decrease_speed_client_->async_send_goal(twist_mux_msgs::action::JoyTurbo::Goal());
        }
    }
    else if (state_ == State::DANGER)
    {
        is_safety_stop.data = true;
        zones_.markers.at(0).color.a = 1.0;
        zones_.markers.at(1).color.a = 1.0;
    }
    else if (state_ == State::FREE)
    {
        is_safety_stop.data = false;
        zones_.markers.at(0).color.a = 0.5;
        zones_.markers.at(1).color.a = 0.5;
        if(state_ != prev_state_ && increase_speed_client_->action_server_is_ready())
        {
            increase_speed_client_->async_send_goal(twist_mux_msgs::action::JoyTurbo::Goal());
        }
    }

    prev_state_ = state_;
    safety_stop_pub_->publish(is_safety_stop);

    if(is_first_msg_)
    {
        for(auto & zone : zones_.markers)
        {
            zone.header.frame_id = msg.header.frame_id;
        }
        is_first_msg_ = false;
    }
    for(auto & zone : zones_.markers)
    {
        zone.header.stamp = now();
    }
    zones_pub_->publish(zones_);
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