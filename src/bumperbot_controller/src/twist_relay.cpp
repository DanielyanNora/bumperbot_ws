#include "bumperbot_controller/twist_relay.hpp"

TwistRelay::TwistRelay() : Node ("twist_relay") {}

void TwistRelay::init()
{
    controller_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/bumperbot_controller/cmd_vel_unstamped", 10,
        [this] (const geometry_msgs::msg::Twist::SharedPtr msg)
        {
            this->controller_twist_callback(msg);
        });
    controller_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "/bumperbot_controller/cmd_vel_stamped", 10);
    joy_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/input_joy/cmd_vel_stamped", 10, [this] (geometry_msgs::msg::TwistStamped::SharedPtr msg)
        {
            this->joy_twist_callback(msg);
        });
    joy_pub_ = create_publisher<geometry_msgs::msg::Twist>(
        "/input_joy/cmd_vel", 10);
}

void TwistRelay::controller_twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    geometry_msgs::msg::TwistStamped twist_stamped;
    twist_stamped.header.stamp = get_clock()->now();
    twist_stamped.twist = *msg;
    controller_pub_->publish(twist_stamped);
}

void TwistRelay::joy_twist_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    geometry_msgs::msg::Twist twist;
    twist = msg->twist;
    joy_pub_->publish(twist);
}

int main(int  argc, char* argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<TwistRelay>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}