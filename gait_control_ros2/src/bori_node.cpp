// Conservative diagonal steps using Pavlov's analytic leg IK.
#include <algorithm>
#include <array>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <sensor_msgs/msg/imu.hpp>
#include <pavlov_mini_msgs/msg/terrain.hpp>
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
    const double max_x = sim ? BoriGait::run_input : .06;
    const double max_y = sim ? .09 : .03;
    const double max_turn = sim ? .80 : .25;
    auto path = node->declare_parameter<std::string>("urdf_path", "");
    BoriGait gait(path);
    if (sim) gait.trot = BoriGait::performance;
    auto& cmd = gait.cmd;
    auto pub = node->create_publisher<Joints>(prefix+"joints_control", 1);
    bool walk = false;
    Twist request;
    auto last = Clock::now(), previous = last;
    bool low = false;
    const bool assisted = node->declare_parameter<bool>("vision_balance", false);
    using Imu = sensor_msgs::msg::Imu;
    using Terrain = pavlov_mini_msgs::msg::Terrain;
    rclcpp::Subscription<Imu>::SharedPtr imu;
    rclcpp::Subscription<Terrain>::SharedPtr terrain;
    std::array<double,4> desired{}, trim{};
    double speed_limit = max_x;
    Clock::time_point imu_until{}, view_until{};
    auto fresh = [&](const auto& stamp, double seconds) {
        const double age = (node->now()-rclcpp::Time(stamp)).seconds();
        return age >= 0 && age <= seconds;
    };
    auto available = [&]() {
        auto now = Clock::now();
        return !assisted || (now < imu_until && now < view_until);
    };
    auto stop = [&]() { walk = false; request = Twist{}; };
    if (assisted) {
        imu = node->create_subscription<Imu>(prefix+"imu_data", 1, [&](Imu::ConstSharedPtr m) {
            const auto& q = m->orientation;
            const auto& g = m->angular_velocity;
            imu_until = {};
            double norm = q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
            if (!(std::abs(norm-1.) < .02) || !std::isfinite(g.x) || !std::isfinite(g.y)
                || m->header.frame_id != "base_link" || !fresh(m->header.stamp,.10)
                || m->orientation_covariance[0] < 0 || m->angular_velocity_covariance[0] < 0
                || 1-2*(q.x*q.x+q.y*q.y) < .93) {
                stop();
                return;
            }
            imu_until = Clock::now()+100ms;
            const double roll = std::atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y));
            const double pitch = std::asin(std::clamp(2*(q.w*q.y-q.x*q.z),-1.,1.));
            // Shorten the high side. X forward, Y left, Z up.
            for (int i=0; i<4; ++i) {
                double dz = (i%2 ? -1 : 1)*(.045*roll+.002*g.x)
                          + (i<2 ? -1 : 1)*(.045*pitch+.002*g.y);
                desired[i] = std::clamp(dz,-.008,.008);
            }
        });
        terrain = node->create_subscription<Terrain>(prefix+"terrain", 1, [&](Terrain::ConstSharedPtr m) {
            view_until = {};
            if (!fresh(m->header.stamp,.20) || !std::isfinite(m->grade_deg)
                || std::abs(m->grade_deg)>8. || (m->kind!="level" && m->kind!="uphill"
                && m->kind!="downhill")) {
                stop();
                return;
            }
            speed_limit = m->kind=="level" ? .04 : .02;
            view_until = Clock::now()+200ms;
        });
    }
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr posture;
    if (sim) {
        posture = node->create_subscription<std_msgs::msg::String>(prefix+"action", 1,
            [&](std_msgs::msg::String::ConstSharedPtr state) {
                bool next = state->data == "sit" || state->data == "prepare:stand";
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
            if (walk && !available()) {
                stop();
                res->result = false;
                res->info = "Need fresh IMU and visible, aligned path";
            }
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
        if (assisted) {
            if (!available()) stop();
            if (now >= imu_until) desired.fill(0.);
            for (int i=0; i<4; ++i)
                trim[i] += std::clamp(desired[i]-trim[i],-.04*dt,.04*dt);
            // Camera covers only the forward corridor. Never initiate motion.
            gait.advance(dt, std::clamp(request.linear.x,0.,speed_limit),0.,0.,.56,false,trim);
        } else if (low) {
            // Keep the shorter legs within reach even on combined stick inputs.
            gait.advance(dt, std::clamp(request.linear.x, -.12, .18),
                         std::clamp(request.linear.y, -.055, .055),
                         std::clamp(request.angular.z, -.5, .5), .45, true);
        } else {
            gait.advance(dt, request.linear.x, request.linear.y, request.angular.z, sim ? BoriGait::run_period : .23);
        }
        cmd.header.stamp = node->now();
        pub->publish(cmd);
    });
    rclcpp::spin(node);
    rclcpp::shutdown();
}
