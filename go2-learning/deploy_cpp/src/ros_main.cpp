#include "viewer.hpp"
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <limits>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <thread>

using Twist = geometry_msgs::msg::Twist;
using Odom = nav_msgs::msg::Odometry;
using Scan = sensor_msgs::msg::LaserScan;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr mjtNum laser_offset[3] = {0.20, 0.0, 0.15};

class VelocityNode : public rclcpp::Node {
public:
    VelocityNode() : Node("go2_controller") {
        odom_pub_ = create_publisher<Odom>("odom", rclcpp::QoS(1));
        scan_pub_ = create_publisher<Scan>("scan", rclcpp::SensorDataQoS());
        tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        geometry_msgs::msg::TransformStamped mount;
        mount.header.stamp = now();
        mount.header.frame_id = "base_link";
        mount.child_frame_id = "laser_link";
        mount.transform.translation.x = laser_offset[0];
        mount.transform.translation.y = laser_offset[1];
        mount.transform.translation.z = laser_offset[2];
        mount.transform.rotation.w = 1.0;
        static_tf_->sendTransform(mount);
        sub_ = create_subscription<Twist>(
            "cmd_vel", rclcpp::QoS(1),
            [this](const Twist& msg) {
                if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.linear.y) ||
                    !std::isfinite(msg.angular.z)) {
                    cmd_ = {};
                    return;
                }
                cmd_[0] = std::clamp(msg.linear.x, -0.5, 1.0);
                cmd_[1] = std::clamp(msg.linear.y, -0.5, 0.5);
                cmd_[2] = std::clamp(msg.angular.z, -1.0, 1.0);
                received_ = Clock::now();
            });
    }

    Command command() const {
        if (Clock::now() - received_ > 500ms) return {};
        return cmd_;
    }

    rclcpp::Time publish_odom(const mjModel& model, const mjData& data, int base)
    {
        Odom msg;
        const auto stamp = now();
        msg.header.stamp = stamp;
        msg.header.frame_id = "odom";
        msg.child_frame_id = "base_link";
        const auto* p = data.xpos + 3 * base;
        const auto* q = data.xquat + 4 * base;
        auto& pose = msg.pose.pose;
        auto& twist = msg.twist.twist;
        pose.position.x = p[0];
        pose.position.y = p[1];
        pose.position.z = p[2];

        pose.orientation.w = q[0];
        pose.orientation.x = q[1];
        pose.orientation.y = q[2];
        pose.orientation.z = q[3];
        mjtNum v[6]{};

        mj_objectVelocity(
            &model,
            &data,
            mjOBJ_XBODY,
            base,
            v,
            1
        );
        twist.angular.x = v[0];
        twist.angular.y = v[1];
        twist.angular.z = v[2];

        twist.linear.x = v[3];
        twist.linear.y = v[4];
        twist.linear.z = v[5];

        odom_pub_ -> publish(msg);
        geometry_msgs::msg::TransformStamped tf;

        tf.header = msg.header;

        tf.child_frame_id = msg.child_frame_id;

        tf.transform.translation.x = pose.position.x;

        tf.transform.translation.y = pose.position.y;

        tf.transform.translation.z = pose.position.z;

        tf.transform.rotation = pose.orientation;

        tf_pub_ -> sendTransform(tf);
        return stamp;
    }

    void publish_scan(const mjModel& model, const mjData& data, int base,
                      const rclcpp::Time& stamp) {
        constexpr int beams = 360;
        Scan scan;
        scan.header.stamp = stamp;
        scan.header.frame_id = "laser_link";
        scan.angle_min = -mjPI;
        scan.angle_increment = 2 * mjPI / beams;
        scan.angle_max = scan.angle_min + (beams - 1) * scan.angle_increment;
        scan.scan_time = 0.1f;
        scan.time_increment = 0.0f;
        scan.range_min = 0.05f;
        scan.range_max = 15.0f;
        scan.ranges.resize(beams, std::numeric_limits<float>::infinity());

        const auto* R = data.xmat + 9 * base;
        const auto* p = data.xpos + 3 * base;
        mjtNum origin[3];
        mju_mulMatVec3(origin, R, laser_offset);
        mju_addTo3(origin, p);
        const mjtByte groups[mjNGROUP] = {1, 0, 0, 0, 0, 0};

        for (int i=0; i< beams; ++i){

            const double theta =
                scan.angle_min + i*scan.angle_increment;

            const mjtNum local[3] = {
                std::cos(theta),
                std::sin(theta),
                0
            };
            mjtNum direction[3];

            mju_mulMatVec3(
                direction,
                R,
                local
            );

            int id = -1;

            const auto d = mj_ray(
                &model,
                &data,
                origin,
                direction,
                groups,
                1,
                -1,
                &id,
                nullptr
            );

            if (d>=scan.range_min && d<=scan.range_max)
                scan.ranges[i] = static_cast<float>(d);

        }
        if (std::isfinite(scan.ranges[180])) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "scan front=%.3f m", scan.ranges[180]);
        }
        scan_pub_ -> publish(scan);

    }

private:
    rclcpp::Publisher<Scan>::SharedPtr scan_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
    rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
    rclcpp::Subscription<Twist>::SharedPtr sub_;
    Command cmd_{};
    Clock::time_point received_ = Clock::now();
};

void check_front_ray(const mjModel& model, const mjData& data, int base) {
    const auto* R = data.xmat + 9 * base;
    const auto* p = data.xpos + 3 * base;
    const mjtNum forward[3] = {1, 0, 0};
    mjtNum origin[3], direction[3];
    mju_mulMatVec3(
        origin,
        R,
        laser_offset
    );

    mju_addTo3(origin,p);

    mju_mulMatVec3(
        direction,
        R,
        forward
    );
    const mjtByte groups[mjNGROUP] = {
        1, 0, 0, 0, 0
    };

    int id = -1;

    const auto distance = mj_ray(
        &model,
        &data,
        origin,
        direction,
        groups,
        1,
        -1,
        &id,
        nullptr
    );

    if (distance >= 0){
        const char* name = mj_id2name(
            &model,
            mjOBJ_GEOM,
            id
        );
        std::cout
            <<"ray: "
            << (name ? name :"unnamed")
            <<"distance"
            << distance
            <<" m"
            << std::endl;
    }

}

int main(int argc, char** argv) try {
    auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
    if (args.size() != 3 && !(args.size() == 4 && args[3] == "view"))
        throw std::runtime_error("Usage: go2_ros scene.mjb actor.onnx [view]");
    auto node = std::make_shared<VelocityNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadModel(args[1].c_str(), nullptr), mj_deleteModel);
    if (!model || !model->nkey || model->nu != 12 || model->nq != 19 ||
        std::abs(model->opt.timestep - .005) > 1e-9)
        throw std::runtime_error("Expected Go2 scene at 200 Hz");
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) throw std::runtime_error("mj_makeData failed");
    const int base = mj_name2id(model.get(), mjOBJ_BODY, "base");
    if (base < 0) throw std::runtime_error("Go2 base not found");
    mj_resetDataKeyframe(model.get(), data.get(), 0);
    Policy policy(args[2]);
    std::unique_ptr<Viewer> viewer;
    if (args.size() == 4) viewer = std::make_unique<Viewer>(*model, true);
    Action last_action{};
    // Optional replay data. Store each simulated pose and its ROS timestamp.
    std::ofstream capture;
    if (const char* path = std::getenv("GO2_TRACE_PATH")) {
        capture.open(path);
        if (!capture) throw std::runtime_error("Cannot open GO2_TRACE_PATH");
        capture << std::setprecision(16);
    }
    auto next = Clock::now();
    std::cout << "Go2 ready: cmd_vel (Twist), timeout 500 ms" << std::endl;
    for (int tick = 0; rclcpp::ok(); ++tick) {
        executor.spin_some();
        Command cmd = node->command();
        if (viewer) {
            bool reset = false;
            if (!viewer->poll(cmd, reset)) break;
            if (reset) {
                mj_resetDataKeyframe(model.get(), data.get(), 0);
                last_action = {};
            }
        }
        mj_forward(model.get(), data.get());
        const auto stamp = node->publish_odom(*model, *data, base);
        if (capture.is_open()) {
            capture << stamp.seconds() << ',' << data->time;
            for (int j = 0; j < model->nq; ++j) capture << ',' << data->qpos[j];
            capture << '\n';
            if (tick % 50 == 0) capture.flush();
        }
        if (tick % 5 == 0) node->publish_scan(*model, *data, base, stamp);
        if (tick % 50 == 0) check_front_ray(*model, *data, base);
        const auto obs = build_observation(*model, *data, cmd, last_action);
        last_action = policy.predict(obs);
        for (int i = 0; i < 12; ++i)
            data->ctrl[i] = model->key_qpos[7+i] + .25 * last_action[i];
        for (int i = 0; i < 4; ++i) mj_step(model.get(), data.get());
        if (tick % 10 == 0)
            std::cout << "t=" << data->time << " cmd=" << cmd[0] << "," << cmd[1]
                      << "," << cmd[2] << " world_x=" << data->qpos[0] << std::endl;
        if (viewer) {
            mj_forward(model.get(), data.get());
            viewer->draw(*model, *data, cmd);
        } else {
            next += 20ms;
            std::this_thread::sleep_until(next);
            if (Clock::now() - next > 150ms) next = Clock::now();
        }
    }
    rclcpp::shutdown();
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
}
