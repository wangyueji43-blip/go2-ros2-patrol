#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

using Twist = geometry_msgs::msg::Twist;
using namespace std::chrono_literals;

class VelocityPublisher : public rclcpp::Node {
public:
    VelocityPublisher() : Node("velocity_publisher") {
        pub_ = create_publisher<Twist>(
            "cmd_vel",
            rclcpp::QoS(1)
        );
        timer_ = create_wall_timer(
            100ms,
            [this](){
                publish_command();
            }
        );
    }

private:
    void publish_command() {
        Twist msg;

        msg.linear.x = 0.5;

        msg.angular.z = 0.3;

        pub_ -> publish(msg);
    }

    rclcpp::Publisher<Twist>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VelocityPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
