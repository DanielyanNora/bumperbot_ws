#include "bumperbot_utils/trajectory_drawer.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>

TrajectoryDrawer::TrajectoryDrawer() : Node("trajectory_drawer") {}

void TrajectoryDrawer::init()
{
    trajectory_.header.frame_id = "odom";

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "bumperbot_controller/odom", 10,
        [this](const nav_msgs::msg::Odometry & msg) {
            this->odometryCallback(msg);
        });

    trajectory_pub_ = create_publisher<nav_msgs::msg::Path>("trajectory", 10);
}

void TrajectoryDrawer::odometryCallback(const nav_msgs::msg::Odometry & msg)
{
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header = msg.header;
    pose_stamped.pose = msg.pose.pose;

    trajectory_.header.stamp = msg.header.stamp;
    trajectory_.poses.push_back(pose_stamped);

    trajectory_pub_->publish(trajectory_);
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectoryDrawer>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
