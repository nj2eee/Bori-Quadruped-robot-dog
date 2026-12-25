// Conservative open-loop diagonal steps using Pavlov's analytic leg IK.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include "kinematics.h"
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
    const double max_x = sim ? .16 : .06;
    const double max_y = sim ? .07 : .03;
    const double max_turn = sim ? .65 : .25;
    auto path = node->declare_parameter<std::string>("urdf_path", "");
    urdf::Model model;
    if (!model.initFile(path)) throw std::runtime_error("Cannot read URDF");
    Kinematics ik(path, "forward");
    const std::array<std::string, 4> legs{"fl","fr","bl","br"};
    Joints cmd;
    for (const auto &leg : legs) {
        for (auto joint : {"hip1_", "hip2_", "knee_"}) {
            auto name = joint + leg;
            if (!model.getJoint(name) || !model.getJoint(name)->limits)
                throw std::runtime_error("Missing joint limits: " + name);
            cmd.name.push_back(name);
        }
    }
    ik.getLegDimentions();
    cmd.position.resize(12);
    auto pub = node->create_publisher<Joints>(prefix+"joints_control", 1);
    bool walk = false;
    Twist request;
    auto last = Clock::now(), previous = last;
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
            request.linear.x = std::clamp(msg->linear.x, -max_x, max_x);
            request.linear.y = std::clamp(msg->linear.y, -max_y, max_y);
            request.angular.z = std::clamp(msg->angular.z, -max_turn, max_turn);
            last = Clock::now();
        });
    constexpr double period = .56, stance = .62;
    double phase = 0, vx = 0, vy = 0, yaw = 0, lift = 0;
    auto timer = node->create_wall_timer(10ms, [&]() {
        auto now = Clock::now();
        if (now-last > 350ms) request = Twist{};
        double dt = std::min(.025, std::chrono::duration<double>(now-previous).count());
        previous = now;
        double alpha = std::min(1., dt/.09);
        vx += alpha*(request.linear.x-vx);
        vy += alpha*(request.linear.y-vy);
        yaw += alpha*(request.angular.z-yaw);
        double amplitude = std::min(1., (std::hypot(vx,vy)+.1*std::abs(yaw))/.02);
        lift += alpha*(amplitude-lift);
        phase = std::fmod(phase+dt/period,1.);
        for (int i=0; i<4; ++i) {
            double p = std::fmod(phase + ((i==1 || i==2) ? .5 : 0.),1.);
            double swing = std::max(0., (p-stance)/(1-stance));
            // Constant ground speed, smooth return with zero lift at both ends.
            double along = p < stance ? .5-p/stance : -.5+swing*swing*(3-2*swing);
            double step = along*period*stance;
            double side = i%2 ? -1 : 1;
            double x = step*(vx-yaw*side*.094);
            double y = side*.040 + step*(vy+yaw*(i<2 ? .092 : -.092));
            double z = -.15 + .014*lift*std::pow(std::sin(PI*swing),2);
            Eigen::Vector3f angles;
            if (!ik.IK_leg_fromRef(legs[i], Eigen::Vector3f(x,y,z), &angles))
                throw std::runtime_error("Unreachable foot");
            for (int j=0; j<3; ++j) {
                auto k = 3*i+j;
                auto limits = model.getJoint(cmd.name[k])->limits;
                if (!std::isfinite(angles[j]) || angles[j]<limits->lower || angles[j]>limits->upper)
                    throw std::runtime_error("Invalid target for "+cmd.name[k]);
                cmd.position[k] = angles[j];
            }
        }
        cmd.header.stamp = node->now();
        pub->publish(cmd);
    });
    rclcpp::spin(node);
    rclcpp::shutdown();
}
