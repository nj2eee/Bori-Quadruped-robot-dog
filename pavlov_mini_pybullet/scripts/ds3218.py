"""DS3218 standard or PRO 180 degree simulation. No serial or hardware output."""
import math
import pybullet as pb


def clip(x, bound):
    return min(bound, max(-bound, x))


class Actuators:
    def __init__(self, sim, voltage=6., mass=2.5, balance=True, model='hybrid',
                 pro_joint='hip2'):
        if not 5 <= voltage <= 6.8 or not 1 <= mass <= 5:
            raise ValueError('Outside model range')
        if model not in ('standard', 'pro', 'hybrid'):
            raise ValueError('Unknown DS3218 model')
        if pro_joint not in ('hip1', 'hip2', 'knee'):
            raise ValueError('Unknown hybrid PRO joint family')
        self.body = sim.robot
        self.ids = sim.index_revolute_joints
        self.names = sim.getRevoluteJointNames()
        self.limits = [pb.getJointInfo(self.body,i)[8:10] for i in self.ids]
        self.joints = {leg: [self.names.index(j+'_'+leg) for j in ('hip1','hip2','knee')]
                       for leg in ('fl','fr','bl','br')}
        links = [(i,pb.getDynamicsInfo(self.body,i)) for i in range(-1,sim.num_joints)]
        scale = mass/sum(info[0] for _,info in links)
        for i,info in links:
            if info[0]:
                pb.changeDynamics(self.body,i,mass=info[0]*scale,
                                  localInertiaDiagonal=[x*scale for x in info[2]])
        # Standard values are estimated by linear scaling from the 6.8 V
        # endpoint. PRO values interpolate the published 5.0 V and 6.8 V
        # endpoints. Both remain unverified approximations at the robot.
        fraction = (voltage-5)/1.8
        standard = (20 * .0980665 * voltage / 6.8,
                    math.pi / 3 / .17 * voltage / 6.8)
        pro = ((21+2.5*fraction)*.0980665,
               math.pi/3*((1-fraction)/.12+fraction/.10))
        self.model = model
        self.pro_joint = pro_joint
        self.joint_models = []
        self.stall_by_joint = []
        self.omega_by_joint = []
        for name in self.names:
            use_pro = model == 'pro' or (model == 'hybrid' and
                                         name.startswith(pro_joint+'_'))
            selected = pro if use_pro else standard
            self.joint_models.append('pro' if use_pro else 'standard')
            self.stall_by_joint.append(selected[0])
            self.omega_by_joint.append(selected[1])
        # Keep the original scalar fields for callers using homogeneous models.
        self.stall = self.stall_by_joint[0] if len(set(self.stall_by_joint)) == 1 else self.stall_by_joint
        self.omega = self.omega_by_joint[0] if len(set(self.omega_by_joint)) == 1 else self.omega_by_joint
        self.balance = balance
        self.tick = 0
        self.held = None
        self.roll = self.pitch = 0.
        self.pitch_reference = 0.
        self.imu = None
        self.heading = None
        self.straight = True
        self.steer = 0.
        self.heading_bias = 0.

    def sample(self):
        # Fused orientation and body-frame gyroscope, sampled at 120 Hz.
        q = pb.getBasePositionAndOrientation(self.body)[1]
        gyro = pb.multiplyTransforms([0]*3,pb.invertTransform([0]*3,q)[1],
                                     pb.getBaseVelocity(self.body)[1],[0,0,0,1])[0]
        self.imu = q,gyro
        r,p,y = pb.getEulerFromQuaternion(q)
        if self.heading is None or not self.straight:
            self.heading = y
            self.heading_bias = 0.
        error = math.remainder(y-self.heading, 2*math.pi)
        # Integrate only during straight strides. Never steer against a turn.
        if self.straight and self.held and any(abs(self.held[h]+.5*self.held[k])>.035
                                                for _,h,k in self.joints.values()):
            self.heading_bias = clip(self.heading_bias+error/120, .055)
        self.steer += .15*(clip(3.*error+.045*gyro[2]+self.heading_bias,.22)-self.steer)
        self.roll += .28*(.045*r+.002*gyro[0]-self.roll)
        self.pitch += .28*(.045*(p-self.pitch_reference)+.002*gyro[1]-self.pitch)

    def stabilize(self, targets):
        out = list(targets)
        for leg,(_,hip,knee) in self.joints.items():
            # Linearized vertical IK about 150 mm stance, shorten high side.
            dz = clip((self.roll if leg[1]=='l' else -self.roll)
                      + (-self.pitch if leg[0]=='f' else self.pitch), .009)
            # Scale sagittal stride differentially to hold a straight heading.
            b,c = targets[hip],targets[knee]
            out[hip] += (b+c/2)*self.steer*(1 if leg[1]=='l' else -1)
            out[hip] += 7.55*dz
            out[knee] -= 15.1*dz
        return out

    def step(self, targets, stabilize=True):
        if self.tick%2 == 0:
            self.sample()
        # 50 Hz zero-order hold on a 240 Hz physics clock.
        if self.held is None or self.tick*50//240 != (self.tick-1)*50//240:
            angles = self.stabilize(targets) if self.balance and stabilize else targets
            if self.held is None:
                self.held = list(angles)
            for i,(target,(low,high)) in enumerate(zip(angles,self.limits)):
                if not math.isfinite(target):
                    raise ValueError('Non-finite joint target')
                if abs(target-self.held[i]) >= math.pi*3/2000:
                    self.held[i] = min(high,max(low,target))
        self.tick += 1
        rates, forces = [], []
        for goal,(position,speed,_,_),stall,omega in zip(
                self.held,pb.getJointStates(self.body,self.ids),
                self.stall_by_joint,self.omega_by_joint):
            rate = clip(32*(goal-position),omega)
            # Motoring torque falls linearly to zero. Braking is stall-limited.
            load = max(0., speed*math.copysign(1.,rate-speed)/omega)
            forces.append(stall*max(0.,1-load))
            rates.append(rate)
        pb.setJointMotorControlArray(self.body,self.ids,pb.VELOCITY_CONTROL,
                                     targetVelocities=rates,forces=forces)
