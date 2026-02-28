#include <bumperbot_localization/odometry_motion_model.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <cmath>
#include <random>

double normalize(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle <= -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double angle_diff(double a, double b)

{
    a = normalize(a);
    b = normalize(b);
    double d1 = a - b;
    double d2 = 2 * M_PI - fabs(d1);

    if (d1 > 0)
        d2 *= -1.0;
    if (fabs(d1) < fabs(d2))
        return d1;
    else {
        return d2;
    }
}

OdometryMotionModel::OdometryMotionModel(const std::string & name) : Node(name)
,alpha1_{0.0}
,alpha2_{0.0}
,alpha3_{0.0}
,alpha4_{0.0}
,nr_samples_{300}
,last_odom_x_{0.0}
,last_odom_y_{0.0}
,last_odom_theta_{0.0}
,is_first_odom_{true}
{

}

void OdometryMotionModel::init()
{
    declare_parameter("alpha1", 0.1);
    declare_parameter("alpha2", 0.1);
    declare_parameter("alpha3", 0.1);
    declare_parameter("alpha4", 0.1);
    declare_parameter("nr_samples", 300);

    alpha1_ = get_parameter("alpha1").as_double();
    alpha2_ = get_parameter("alpha2").as_double();
    alpha3_ = get_parameter("alpha3").as_double();
    alpha4_ = get_parameter("alpha4").as_double();
    nr_samples_ = get_parameter("nr_samples").as_int();

    if (nr_samples_ > 0)
        samples_.poses = std::vector<geometry_msgs::msg::Pose>(nr_samples_, geometry_msgs::msg::Pose());
    else{
        RCLCPP_FATAL_STREAM(get_logger(), "Invalid number of Samples requested: " << nr_samples_);
        return;
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("bumperbot_controller/odom" , 10, [this](const nav_msgs::msg::Odometry & odom)
                                                            {
                                                                this->odomCallback(odom);
                                                            });
    pose_array_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("odometry_motion_model/samples", 10);
}

void OdometryMotionModel::odomCallback(const nav_msgs::msg::Odometry & odom)
{
    tf2::Quaternion q(odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);

    double roll, pich, yaw;
    m.getRPY(roll, pich, yaw);

    if (is_first_odom_)
    {
        last_odom_x_ = odom.pose.pose.position.x;
        last_odom_y_ = odom.pose.pose.position.y;
        last_odom_theta_ = yaw;
        samples_.header.frame_id = odom.header.frame_id;
        is_first_odom_ = false;
        return;
    }

    double odom_x_increment = odom.pose.pose.position.x - last_odom_x_;
    double odom_y_increment = odom.pose.pose.position.y - last_odom_y_;
    double odom_theta_increment = angle_diff(yaw, last_odom_theta_);

    double delta_rot1 = 0.0;
    if (sqrt(pow(odom_x_increment, 2) + pow(odom_y_increment, 2)) > 0.01)
        delta_rot1 = angle_diff(atan2(odom_y_increment, odom_x_increment), yaw);
    
    double delta_transl = sqrt(pow(odom_x_increment, 2) + pow(odom_y_increment, 2));
    double delta_rot2 = angle_diff(odom_theta_increment, delta_rot1);

     double rot1_variance = alpha1_ * std::abs(delta_rot1) + alpha2_ * delta_transl;
     double transl_variance = alpha3_ * delta_transl + alpha4_ * (std::abs(delta_rot1) + std::abs(delta_rot2));
     double rot2_variance = alpha1_ * std::abs(delta_rot2) + alpha2_ * delta_transl;

     unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
     std::default_random_engine noise_generator(seed);
     std::normal_distribution<double> rot1_noise(0.0, rot1_variance);
     std::normal_distribution<double> transl_noise(0.0, transl_variance);
     std::normal_distribution<double> rot2_noise(0.0, rot2_variance);

     for (auto & sample_pose : samples_.poses)
     {
         double noisy_rot1   = delta_rot1   - rot1_noise(noise_generator);
         double noisy_transl = delta_transl - transl_noise(noise_generator);
         double noisy_rot2   = delta_rot2   - rot2_noise(noise_generator);

         sample_pose.position.x += noisy_transl * std::cos(last_odom_theta_ + noisy_rot1);
         sample_pose.position.y += noisy_transl * std::sin(last_odom_theta_ + noisy_rot1);

         tf2::Quaternion q;
         double sample_yaw = tf2::getYaw(sample_pose.orientation);
         q.setRPY(0.0, 0.0, sample_yaw + noisy_rot1 + noisy_rot2);
         sample_pose.orientation.x = q.x();
         sample_pose.orientation.y = q.y();
         sample_pose.orientation.z = q.z();
         sample_pose.orientation.w = q.w();
     }

     last_odom_x_ = odom.pose.pose.position.x;
     last_odom_y_ = odom.pose.pose.position.y;
     last_odom_theta_ = yaw;

     samples_.header.stamp = odom.header.stamp;
     pose_array_pub_->publish(samples_);
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OdometryMotionModel>("odometry_motion_model");
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}