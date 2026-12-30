#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

using Twist = geometry_msgs::msg::Twist;

class VelocityListener : public rclcpp::Node {
public:
    VelocityListener() : Node("velocity_listener") {
        sub_ = create_subscription<Twist>(
            "cmd_vel",

            rclcpp::QoS(1),

            [this](const Twist& msg){
                RCLCPP_INFO(
                    get_logger(),
                    "vx=%.2f vy=%.2f wz=%.2f",
                    msg.linear.x,
                    msg.linear.y,
                    msg.angular.z
                );

            }
        );
    }

private:
    rclcpp::Subscription<Twist>::SharedPtr sub_;

};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<VelocityListener>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}


