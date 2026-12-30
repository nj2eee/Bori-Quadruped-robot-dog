#pragma once
#include <algorithm>
#include <array>
#include <cmath>

struct MotionGuard {
    double roll=0, pitch=0, gx=0, gy=0, caution=0, work=0, unsupported=0;
    bool cooling=false, powerSlow=false, powerFault=false;
    std::array<int,4> votes{};
    std::array<bool,4> feet{};
    std::array<double,4> drop{};

    void imu(double dt, double r, double p, double x, double y) {
        const double a = dt/(.035+dt);
        roll += a*(r-roll);
        pitch += a*(p-pitch);
        gx += a*(x-gx);
        gy += a*(y-gy);
        if (std::hypot(roll,pitch)>.105 || std::hypot(roll+.055*gx,pitch+.055*gy)>.16)
            caution = .8;
    }

    void power(double volts, double amps, double limit) {
        const double load = std::abs(amps)/limit;
        powerFault = !(volts>10.2 && volts<=12.7 && load<1.);
        if (powerFault || volts<10.8 || load>.8) powerSlow=true;
        else if (volts>11.1 && load<.7) powerSlow=false;
    }

    template<class Feet> void sample(const Feet& inputs) {
        for (int i=0;i<4;++i) {
            votes[i]=std::clamp(votes[i]+(inputs[i]?1:-1),-2,2);
            if (std::abs(votes[i])==2) feet[i]=votes[i]>0;
        }
    }

    // Timed duty budget. No temperature or torque feedback on three-wire servos.
    void tick(double dt, bool moving, bool fast) {
        caution=std::max(0.,caution-dt);
        unsupported=std::count(feet.begin(),feet.end(),true) ? 0. : unsupported+dt;
        work=std::max(0.,work+dt*(moving ? (powerSlow || fast ? 3. : 1.) : -.5));
        if (work>=180.) cooling=true;
        if (work<=60.) cooling=false;
    }

    double correction(int i,double phase,double dt,bool enabled) {
        const bool seek=enabled && phase>.14 && phase<.48 && !feet[i]
            && std::count(feet.begin(),feet.end(),true)>=2;
        drop[i]+=std::clamp((seek?-.002:0.)-drop[i],-.03*dt,.04*dt);
        return drop[i];
    }
};

struct JointFilter {
    bool initialized=false;
    double ramp=0, position=0;
    double update(double target,double dt) {
        if (!initialized) {
            initialized=true;
            return position=ramp=target;
        }
        // Slew followed by a lag bounds speed at 4 rad/s and acceleration
        // at 2*4/.04 rad/s², including a full reversal at variable dt.
        ramp+=std::clamp(target-ramp,-4*dt,4*dt);
        position+=(ramp-position)*dt/(.04+dt);
        return position;
    }
};
