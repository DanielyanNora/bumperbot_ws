#include "bumperbot_cpp_examples/simple_service_client.hpp"

using namespace std::chrono_literals;

SimpleServiceClient::SimpleServiceClient(int a, int b) : Node("simple_service_client")
{
    request_ = std::make_shared<bumperbot_msgs::srv::AddTwoInts::Request>();
    request_->a = a;
    request_->b = b;
}

void SimpleServiceClient::init()
{
    client_ = create_client<bumperbot_msgs::srv::AddTwoInts>("add_two_ints");

    while (!client_->wait_for_service(1s))
    {
        if (!rclcpp::ok())
        {
            RCLCPP_ERROR(get_logger(), "Interrupted while waiting for the service");
            return;
        }
        RCLCPP_INFO(get_logger(), "Service not available, waiting again...");
    }
    auto result = client_->async_send_request(request_, [this] 
                (rclcpp::Client<bumperbot_msgs::srv::AddTwoInts>::SharedFuture future)
                {
                    this->responseCallback(future);
                }
            );
    
}

void SimpleServiceClient::responseCallback(rclcpp::Client<bumperbot_msgs::srv::AddTwoInts>::SharedFuture future)
{
    if (future.valid())
        RCLCPP_INFO_STREAM(get_logger(), "Service Response " << future.get()->sum);
    else
        RCLCPP_ERROR(get_logger(), "service Failure");
}

int main (int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    if(argc != 3)
    {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Wrong number of arguments! Usage: simple_service_client A B");
        return 1;
    }

    auto node = std::make_shared<SimpleServiceClient>(atoi(argv[1]), atoi(argv[2]));
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}