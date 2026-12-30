// Conservative diagonal steps using Pavlov's analytic leg IK.
#include <algorithm>
#include <array>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <sensor_msgs/msg/imu.hpp>
#include <pavlov_mini_msgs/msg/terrain.hpp>
#include <cmath>
#include "bori_gait.h"
#include "motion_guard.h"
#include <sensor_msgs/msg/battery_state.hpp>
#include <pavlov_mini_msgs/msg/contact_detection.hpp>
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
    const bool simulation = prefix == "/bori_sim/";
    const bool sim = simulation && !node->declare_parameter<bool>("hardware_profile",false);
    const double limit = node->declare_parameter<double>("pack_limit_a",0.);
    if (!(limit>=0 && limit<=32.)) throw std::invalid_argument("Invalid pack_limit_a");
    MotionGuard guard;
    std::array<JointFilter,12> filters{};
    auto drive = node->create_publisher<Twist>(prefix+"guarded_vel",1);
    auto status = node->create_publisher<std_msgs::msg::String>(prefix+"motion_guard",1);
    const double max_x = sim ? BoriGait::run_input : .06;
    const double max_y = sim ? .09 : .03;
    const double max_turn = sim ? .80 : .25;
    auto path = node->declare_parameter<std::string>("urdf_path", "");
    BoriGait gait(path);
    if (sim) gait.trot = BoriGait::performance;
    auto& cmd = gait.cmd;
    auto pub = node->create_publisher<Joints>(prefix+"joints_control", 1);
    bool walk = false;
    double yaw = 0., reference = 0., yaw_integral = 0.;
    bool heading_locked = false;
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
    Clock::time_point imu_until{}, view_until{}, feet_until{}, power_until{}, last_imu{}, rough_until{};
    auto fresh = [&](const auto& stamp, double seconds) {
        const double age = (node->now()-rclcpp::Time(stamp)).seconds();
        return age >= 0 && age <= seconds;
    };
    auto available = [&]() {
        auto now = Clock::now();
        return now<imu_until && now<feet_until && guard.unsupported<.15
            && !guard.cooling && (!assisted || now<view_until)
            && (!limit || (now<power_until && !guard.powerFault));
    };
    auto stop = [&]() { heading_locked = false; walk = false; request = Twist{}; };
    using Feet = pavlov_mini_msgs::msg::ContactDetection;
    using Pack = sensor_msgs::msg::BatteryState;
    auto feet = node->create_subscription<Feet>(prefix+"contact_detection",1,[&](Feet::ConstSharedPtr m) {
        if (m->feet_stance.size()!=4 || !fresh(m->header.stamp,.10)) {
            feet_until={};
            stop();
            return;
        }
        guard.sample(m->feet_stance);
        feet_until=Clock::now()+100ms;
    });
    auto power = node->create_subscription<Pack>(prefix+"pack",1,[&](Pack::ConstSharedPtr m) {
        if (!limit) return;
        power_until={};
        if (m->present && fresh(m->header.stamp,.15)) {
            guard.power(m->voltage,m->current,limit);
            power_until=Clock::now()+150ms;
        }
        if (!available()) stop();
    });
    {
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
            yaw = std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
            const double roll = std::atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y));
            const double pitch = std::asin(std::clamp(2*(q.w*q.y-q.x*q.z),-1.,1.));
            auto t=Clock::now();
            guard.imu(std::min(.1,std::chrono::duration<double>(t-last_imu).count()),roll,pitch,g.x,g.y);
            last_imu=t;
            // Shorten the high side. X forward, Y left, Z up.
            for (int i=0; i<4; ++i) {
                double dz = (i%2 ? -1 : 1)*(.045*guard.roll+.002*guard.gx)
                          + (i<2 ? -1 : 1)*(.045*guard.pitch+.002*guard.gy);
                desired[i] = std::clamp(dz,-.008,.008);
            }
        });
        terrain = node->create_subscription<Terrain>(prefix+"terrain", 1, [&](Terrain::ConstSharedPtr m) {
            if (!assisted) {
                if (fresh(m->header.stamp,.20) && (m->kind!="level" || std::abs(m->grade_deg)>3.))
                    rough_until=Clock::now()+600ms;
                return;
            }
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
            if (walk && (!available() || std::count(guard.feet.begin(),guard.feet.end(),true)<2)) {
                stop();
                res->result = false;
                res->info = "Check motion_guard, sensor freshness and support";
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
        const double elapsed=std::chrono::duration<double>(now-previous).count();
        double dt=std::min(.025,elapsed);
        previous = now;
        const bool moving=request.linear.x || request.linear.y || request.angular.z;
        guard.tick(elapsed,moving,std::abs(request.linear.x)>.2 && guard.work<120.);
        if (!available()) stop();
        const bool slow=guard.caution>0 || guard.powerSlow || guard.work>=120. || now<rough_until;
        Twist output=request;
        if (slow) {
            const double scale=std::max({1.,std::abs(output.linear.x)/(sim?.14:.03),
                std::abs(output.linear.y)/(sim?.045:.015),std::abs(output.angular.z)/(sim?.4:.125)});
            output.linear.x/=scale;
            output.linear.y/=scale;
            output.angular.z/=scale;
        }
        if (assisted) {
            output.linear.x=std::clamp(output.linear.x,0.,speed_limit);
            output.linear.y=output.angular.z=0.;
        } else if (low) {
            output.linear.x=std::clamp(output.linear.x,-.12,.18);
            output.linear.y=std::clamp(output.linear.y,-.055,.055);
            output.angular.z=std::clamp(output.angular.z,-.5,.5);
        }
        // The flat simulator has its own inner heading loop. Use the BNO085
        // for small straight-line corrections in the physical profile.
        if (!sim && output.linear.x>0. && output.linear.y==0. && output.angular.z==0.) {
            if (!heading_locked) {
                reference = yaw;
                yaw_integral = 0.;
                heading_locked = true;
            }
            const double error = std::remainder(reference-yaw,2*std::acos(-1.));
            yaw_integral = std::clamp(yaw_integral+dt*error,-.02,.02);
            output.angular.z = std::clamp(.8*error+.4*yaw_integral,-.04,.04);
        } else {
            heading_locked = false;
        }
        drive->publish(output);
        std_msgs::msg::String state;
        state.data=guard.cooling ? "cooldown" : limit && (now>=power_until || guard.powerFault) ? "pack_stop" :
            now>=imu_until ? "imu_stop" : now>=feet_until || guard.unsupported>=.15 ? "contact_stop" :
            assisted && now>=view_until ? "vision_stop" : !walk ? "idle" : slow ? "limited" : "normal";
        status->publish(state);
        if (now>=imu_until) desired.fill(0.);
        for (int i=0;i<4;++i) {
            double goal=0.;
            if (!sim || assisted) {
                goal=desired[i]+guard.correction(i,gait.leg_phase(i),dt,
                    walk && moving && !low && std::abs(output.linear.x)<=.06);
            }
            trim[i]+=std::clamp(std::clamp(goal,-.008,.008)-trim[i],-.04*dt,.04*dt);
        }
        gait.advance(dt,output.linear.x,output.linear.y,output.angular.z,
                     assisted?.56:low?.45:sim?BoriGait::run_period:.23,low && !assisted,trim);
        if (!sim) for (int i=0;i<12;++i)
            cmd.position[i]=filters[i].update(cmd.position[i],dt);
        cmd.header.stamp = node->now();
        pub->publish(cmd);
    });
    rclcpp::spin(node);
    rclcpp::shutdown();
}
