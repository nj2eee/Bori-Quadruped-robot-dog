"""HP webcam ball preview. Real ROS commands require --drive and a manually armed bridge."""
import argparse
from pathlib import Path
import sys
import time
import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from ball_tracker import Tracker, overlay


class Drive:
    """No authority to arm the bridge. Only start from a fresh, upright, armed state."""
    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import Imu
        from std_msgs.msg import Bool
        from pavlov_mini_msgs.srv import SetGait
        self.node, self.Twist, self.Request = node, Twist, SetGait.Request
        self.publisher = node.create_publisher(Twist,'vel_cmd',1)
        self.gait = node.create_client(SetGait,'set_gait')
        self.armed_until = self.level_until = 0.
        self.pending = None
        node.create_subscription(Bool,'armed',self.armed,1)
        node.create_subscription(Imu,'imu_data',self.orientation,1)

    def armed(self, msg):
        self.armed_until = time.monotonic()+.2 if msg.data else 0.

    def orientation(self, msg):
        q = msg.orientation
        t = msg.header.stamp
        age = self.node.get_clock().now().nanoseconds - (t.sec*10**9+t.nanosec)
        ok = (0 <= age < 150_000_000 and msg.header.frame_id=='base_link'
              and msg.orientation_covariance[0]>=0
              and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<.02
              and 1-2*(q.x*q.x+q.y*q.y)>.96)
        self.level_until = time.monotonic()+.12 if ok else 0.

    def ready(self):
        return (time.monotonic()<min(self.armed_until,self.level_until)
                and self.gait.service_is_ready() and self.node.count_publishers('vel_cmd')==1)

    def start(self):
        if not self.ready():
            print('Need armed bridge, level IMU, active controller and exclusive velocity access.')
            return False
        self.pending = self.gait.call_async(self.Request(gait_filename='walk'))
        return True

    def stop(self):
        if self.pending is not None:
            self.publisher.publish(self.Twist())
            if self.gait.service_is_ready():
                self.gait.call_async(self.Request(gait_filename='stop'))
            self.pending = None

    def command(self, result):
        if not self.ready() or self.pending is None or result[0]=='Camera fault':
            self.stop()
            return False
        if self.pending.done():
            if not self.pending.result().result:
                self.stop()
                return False
            msg = self.Twist()
            msg.linear.x = min(.04,result[1])
            msg.angular.z = max(-.2,min(.2,result[2]))
            self.publisher.publish(msg)
        return True


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--camera',default='0')
    cli.add_argument('--stop-fraction',type=float,default=.18)
    cli.add_argument('--drive',action='store_true',help='Enable supervised ROS commands after calibration')
    args = cli.parse_args()
    tracker = Tracker(args.stop_fraction)
    drive = None
    if args.drive:
        import rclpy
        rclpy.init(args=[])
        node = rclpy.create_node('ball_camera',namespace='/bori')
        drive = Drive(node)
    window = ('BORI - HARDWARE' if drive else 'BORI - Preview only')+' | L toggle   Space stop   Esc exit'
    cam = cv2.VideoCapture(int(args.camera) if args.camera.isdecimal() else args.camera)
    cam.set(cv2.CAP_PROP_BUFFERSIZE,1)
    cam.set(cv2.CAP_PROP_FRAME_WIDTH,640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
    active = False
    previous = time.monotonic()
    try:
        while True:
            start = time.monotonic()
            ok, frame = cam.read()
            if not ok:
                raise RuntimeError('Camera disconnected or could not open')
            if drive:
                for _ in range(8):
                    rclpy.spin_once(node,timeout_sec=0.)
            now = time.monotonic()
            result = tracker.update(frame,start,now)
            failed = result[0]=='Camera fault' or now-previous>.25
            previous = now
            if failed:
                active = False
                if drive:
                    drive.stop()
                result = ('Camera fault',0.,0.,None)
            if not active:
                result = ('Camera fault' if failed else 'Off',0.,0.,result[3])
            elif drive:
                result = (result[0],min(.04,result[1]),max(-.2,min(.2,result[2])),result[3])
            cv2.imshow(window,overlay(frame,result))
            key = cv2.waitKey(1) & 255
            if key==27 or cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:
                break
            if key==32 or (active and key in (76,108)):
                active = False
                if drive:
                    drive.stop()
            elif not active and not failed and key in (76,108):
                tracker = Tracker(args.stop_fraction)
                active = not drive or drive.start()
            elif active and drive:
                if time.monotonic()-start>.25:
                    drive.stop()
                    active = False
                else:
                    active = drive.command(result)
    finally:
        if drive:
            drive.stop()
            node.destroy_node()
            rclpy.try_shutdown()
        cam.release()
        cv2.destroyAllWindows()


if __name__=='__main__':
    main()
