#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "kinematics.h"
#include <sensor_msgs/msg/joint_state.hpp>

// Fixed-time benchmark and wall-clock controller use the same IK and filters.
class BoriGait {
    urdf::Model model;
    Kinematics ik;
    const std::array<std::string, 4> legs{"fl","fr","bl","br"};
    double phase, vx = 0, vy = 0, yaw = 0, lift = 0;
public:
    // Only the simulator and the offline sampler opt into a fast trot.
    struct Trot {
        double duty = .62, depth = .15, clearance = .014, delay = 0., offset = 0.;
        bool shape_commands = false;
    } trot;
    static constexpr double run_input = .56;
    static constexpr double run_period = .21;
    static constexpr Trot performance{.58, .175, .014, .075, .010, true};
private:
    double blend = 0.;
    bool initialized = false;
    double fast_time = 0.;
public:
    sensor_msgs::msg::JointState cmd;
    explicit BoriGait(const std::string& path, double initial = 0)
        : ik(path, "forward"), phase(initial) {
        if (!model.initFile(path)) throw std::runtime_error("Cannot read URDF");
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
    }

    double leg_phase(int i) const { return std::fmod(phase + ((i==1 || i==2) ? .5 : 0.),1.); }

    void advance(double dt, double forward, double lateral, double turn, double fast_period, bool low = false,
                 const std::array<double,4>& trim = {}) {
        // Reserve stride margin on the standard DS3218 during fast transitions.
        if (trot.shape_commands) {
            fast_time = forward>.50 ? std::min(1.5,fast_time+dt) : 0.;
            const double ceiling = .52+.04*std::clamp((fast_time-.5),0.,1.);
            forward = std::min(ceiling,forward);
        }
        double alpha = std::min(1., dt/.09);
        vx += alpha*(forward-vx);
        vy += alpha*(lateral-vy);
        yaw += alpha*(turn-yaw);
        double amplitude = std::min(1., (std::hypot(vx,vy)+.1*std::abs(yaw))/.02);
        lift += alpha*(amplitude-lift);
        double period = .56 + (fast_period-.56)*std::clamp((std::abs(vx)-.16)/.10,0.,1.);
        // Blend gradually so the robot can brake back to the normal stance.
        double weight = low ? 0. : std::clamp((forward-.20)/.14,0.,1.);
        blend += std::clamp(weight-blend, -dt/.30, dt/.30);
        double stance = .62 + blend*(trot.duty-.62);
        phase = std::fmod(phase+dt/period,1.);
        for (int i=0; i<4; ++i) {
            double p = leg_phase(i);
            double swing = std::max(0., (p-stance)/(1-stance));
            // Constant ground speed, smooth return with zero lift at both ends.
            double along = p < stance ? .5-p/stance : -.5+swing*swing*(3-2*swing);
            double step = along*period*stance;
            double side = i%2 ? -1 : 1;
            double x = step*(vx-yaw*side*.094);
            double y = side*.040 + step*(vy+yaw*(i<2 ? .092 : -.092));
            double z = (low ? -.10 : -.15) + (low ? .009 : .014)*lift*std::pow(std::sin(PI*swing),2);
            if (blend > 0. && !low) {
                double foot_phase = std::fmod(p+1.-blend*trot.delay,1.);
                double swing_z = std::max(0., (foot_phase-stance)/(1-stance));
                double clearance = .014 + blend*(trot.clearance-.014);
                z = -.15 - blend*(trot.depth-.15) + clearance*lift*std::pow(std::sin(PI*swing_z),2);
                x += blend*trot.offset;
            }
            z += trim[i];
            Eigen::Vector3f angles;
            if (!ik.IK_leg_fromRef(legs[i], Eigen::Vector3f(x,y,z), &angles))
                throw std::runtime_error("Unreachable foot");
            for (int j=0; j<3; ++j) {
                auto k = 3*i+j;
                auto limits = model.getJoint(cmd.name[k])->limits;
                if (!std::isfinite(angles[j]) || angles[j]<limits->lower || angles[j]>limits->upper)
                    throw std::runtime_error("Invalid target for "+cmd.name[k]);
                // Filter the performance profile at the command source.
                // Keep the faster bandwidth during the short swing of a run.
                if (initialized && trot.shape_commands && !low && forward>0 && lateral==0 && turn==0) {
                    const double tau = .035 - .030*blend;
                    cmd.position[k] += dt/(tau+dt)*(angles[j]-cmd.position[k]);
                } else {
                    cmd.position[k] = angles[j];
                }
            }
        }
        initialized = true;
    }
};
