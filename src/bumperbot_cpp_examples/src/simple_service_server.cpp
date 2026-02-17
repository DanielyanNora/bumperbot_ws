#include "bumperbot_cpp_examples/simple_service_server.hpp"

SimpleServiceServer::SimpleServiceServer() : Node("simple_service_server") {}

void SimpleServiceServer::init()
{
    service_ = create_service<bumperbot_msgs::srv::AddTwoInts>("add_two_ints",
        [this](
            std::shared_ptr<bumperbot_msgs::srv::AddTwoInts::Request> req,
            std::shared_ptr<bumperbot_msgs::srv::AddTwoInts::Response> res
        )
        {
            this->serviceCallback(req, res);
        }
    );

    RCLCPP_INFO_STREAM(get_logger(), "Service_add_ints ready");
}

void SimpleServiceServer::serviceCallback(std::shared_ptr<bumperbot_msgs::srv::AddTwoInts::Request> req,
                                        std::shared_ptr<bumperbot_msgs::srv::AddTwoInts::Response> res)
{
    RCLCPP_INFO_STREAM(get_logger(), "New Request Recieved a: " << req->a << " b: " << req->b);
    res->sum = req->a + req->b;
    RCLCPP_INFO_STREAM(get_logger(), "Response sum: " << res->sum);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<SimpleServiceServer>();
    node->init();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}