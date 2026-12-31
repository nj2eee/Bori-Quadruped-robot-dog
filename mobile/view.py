"""Render pilot telemetry without ever advertising a drive topic."""
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from drive import Viewer, pg, pb, rclpy, PoseStamped, JointState, String, math


def main():
    rclpy.init(args=[])
    node = rclpy.create_node('bori_mobile_view')
    state = {}
    def record(key, value):
        state[key] = (time.monotonic(), value)
    node.create_subscription(PoseStamped, '/bori_sim/ground_truth',
                             lambda m: record('pose', m.pose), 1)
    node.create_subscription(JointState, '/bori_sim/joints_state',
                             lambda m: record('joints', m), 1)
    node.create_subscription(String, '/bori_sim/action',
                             lambda m: record('action', m.data), 1)
    view = Viewer()
    pg.display.set_caption('Bori | Mobile pilot')
    clock = pg.time.Clock()
    previous = None
    speed = 0.
    try:
        while rclpy.ok():
            for event in pg.event.get():
                if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                    return
            for _ in range(6):
                rclpy.spin_once(node, timeout_sec=0.)
            now = time.monotonic()
            fresh = all(now-state.get(k,(-1,None))[0] < .4 for k in ('pose','joints'))
            pose, joints, label = None, None, 'Waiting for simulator'
            if fresh:
                pose, joints = state['pose'][1], state['joints'][1]
                p = pose.position
                if not previous or now-previous[0] >= .3:
                    if previous:
                        speed = 100*math.hypot(p.x-previous[1],p.y-previous[2])/(now-previous[0])
                    previous = (now,p.x,p.y)
                label = state.get('action',(0,'idle'))[1].title()
                if label == 'Idle' and speed > 1:
                    label = 'Moving'
            else:
                previous, speed = None, 0.
            view.draw(pose,joints,label,speed,footer='Phone control    /    Esc closes this view only')
            if fresh and '--check' in sys.argv:
                print('Rendered a live frame with',len(joints.position),'joints')
                return
            clock.tick(20)
    finally:
        pg.quit()
        pb.disconnect()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
