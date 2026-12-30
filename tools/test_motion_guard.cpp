#include "motion_guard.h"
#include <cassert>
#include <iostream>

int main() {
    MotionGuard guard;
    JointFilter joint;
    double x=joint.update(0,.01), v=0;
    for(int i=0;i<1000;i++) {
        double dt=.005+.005*(i%5);
        double next=joint.update((i/20)%2 ? 1. : -1.,dt);
        double speed=(next-x)/dt;
        assert(std::abs(speed)<=4.000001 && std::abs(speed-v)<=200.000001*dt);
        x=next;
        v=speed;
    }
    std::array<bool,4> feet{false,true,true,true};
    guard.sample(feet);
    assert(!guard.feet[1]);
    guard.sample(feet);
    for(int i=0;i<10;i++) guard.correction(0,.3,.01,true);
    assert(guard.drop[0]==-.002);
    for(int i=0;i<10;i++) guard.correction(0,.6,.01,true);
    assert(guard.drop[0]==0.);
    guard.imu(.01,.1,0,0,0);
    assert(guard.roll<.03 && !guard.caution);
    guard.imu(.1,.22,0,0,0);
    assert(guard.caution>0);
    guard.tick(.9,false,false);
    assert(!guard.caution);
    guard.power(10.6,2.,10.);
    assert(guard.powerSlow && !guard.powerFault);
    guard.power(11.,2.,10.);
    assert(guard.powerSlow);
    guard.power(12.,-11.,10.);
    assert(guard.powerFault);
    guard.power(12.,0.,10.);
    for(int i=0;i<6001;i++) guard.tick(.01,true,true);
    assert(guard.cooling);
    for(int i=0;i<24100;i++) guard.tick(.01,false,false);
    assert(!guard.cooling);
    feet.fill(false);
    for(int i=0;i<4;i++) guard.sample(feet);
    guard.tick(.2,true,false);
    assert(guard.unsupported>=.15);
    std::cout<<"PASS slew, acceleration, contact, IMU, pack and cooldown\n";
}
