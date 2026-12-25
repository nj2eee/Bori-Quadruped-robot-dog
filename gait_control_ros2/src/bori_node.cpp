// Conservative open-loop diagonal steps using Pavlov's analytic leg IK.
#include <algorithm>
#include <array>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include "bori_gait.h"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <pavlov_mini_msgs/srv/set_gait.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Gait = pavlov_mini_msgs::srv::SetGait;
using Twist = geometry_msgs::msg::Twist;
using Joints = sensor_msgs::msg::JointState;

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("bori_controller");
    auto prefix = "/" + node->declare_parameter<std::string>("robot_name", "bori_sim") + "/";
    const bool sim = prefix == "/bori_sim/";
    const double max_x = sim ? .66 : .06;
    const double max_y = sim ? .09 : .03;
    const double max_turn = sim ? .80 : .25;
    auto path = node->declare_parameter<std::string>("urdf_path", "");
    BoriGait gait(path);
    auto& cmd = gait.cmd;
    auto pub = node->create_publisher<Joints>(prefix+"joints_control", 1);
    bool walk = false;
    Twist request;
    auto last = Clock::now(), previous = last;
    bool low = false;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr posture;
    if (sim) {
        posture = node->create_subscription<std_msgs::msg::String>(prefix+"action", 1,
            [&](std_msgs::msg::String::ConstSharedPtr state) {
                bool next = state->data == "sit";
                if (low != next) request = Twist{};
                low = next;
            });
    }
    auto service = node->create_service<Gait>(prefix+"set_gait",
        [&](Gait::Request::SharedPtr req, Gait::Response::SharedPtr res) {
            auto name = req->gait_filename;
            res->result = name == "stop" || name == "walk";
            res->info = res->result ? name : "Use walk or stop";
            walk = res->result && name == "walk";
            request = Twist{};
        });
    auto sub = node->create_subscription<Twist>(prefix+"vel_cmd", 1,
        [&](Twist::ConstSharedPtr msg) {
            request = Twist{};
            if (!walk || !std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y)
                    || !std::isfinite(msg->angular.z)) return;
            request.linear.x = std::clamp(msg->linear.x, sim ? -.20 : -max_x, max_x);
            request.linear.y = std::clamp(msg->linear.y, -max_y, max_y);
            request.angular.z = std::clamp(msg->angular.z, -max_turn, max_turn);
            last = Clock::now();
        });
    auto timer = node->create_wall_timer(10ms, [&]() {
        auto now = Clock::now();
        if (now-last > 350ms) request = Twist{};
        double dt = std::min(.025, std::chrono::duration<double>(now-previous).count());
        previous = now;
        if (low) {
            // Keep the shorter legs within reach even on combined stick inputs.
            gait.advance(dt, std::clamp(request.linear.x, -.12, .18),
                         std::clamp(request.linear.y, -.055, .055),
                         std::clamp(request.angular.z, -.5, .5), .45, true);
        } else {
            gait.advance(dt, request.linear.x, request.linear.y, request.angular.z, .23);
        }
        cmd.header.stamp = node->now();
        pub->publish(cmd);
    });
    rclcpp::spin(node);
    rclcpp::shutdown();
}
