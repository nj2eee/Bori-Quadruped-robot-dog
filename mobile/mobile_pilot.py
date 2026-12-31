"""One paired browser. Network threads never call Bullet or ROS."""
import base64
import json
import math
import os
from pathlib import Path
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pybullet as pb
from std_msgs.msg import String
from std_srvs.srv import SetBool
from geometry_msgs.msg import Twist
from pavlov_mini_msgs.srv import SetGait
from pavlov_mini_msgs.msg import Terrain

ROOT = Path(__file__).parent
ZERO = (0., 0., 0.)


class MobilePilot:
    def __init__(self, node):
        self.node = node
        self.mode = 'look' if node.look else 'twist' if node.twist else 'course' if node.course else 'pilot'
        self.lock = threading.Lock()
        self.latest = None
        self.stop_pending = False
        self.owner = None
        self.sequence = -1
        self.state = {}
        self.scan = []
        self.axes = ZERO
        self.speed = 'Walk'
        self.active = False
        self.reply = ''
        self.guard = self.face = self.terrain = '—'
        self.authorized = 0.
        self.rest_client = node.create_client(SetBool,'/bori_sim/face_rest')
        if hasattr(node, 'ball'):
            node.ball.mobile = True
        node.create_subscription(String,'/bori_sim/expression',lambda m:setattr(self,'face',m.data),1)
        node.create_subscription(String,'/bori_sim/motion_guard',lambda m:setattr(self,'guard',m.data),1)
        node.create_subscription(Terrain,'/bori_sim/terrain',lambda m:setattr(self,'terrain',m.kind),1)
        node.create_subscription(Twist,'/bori_sim/guarded_vel',lambda m:setattr(self,'authorized',m.linear.x),1)
        token = secrets.token_urlsafe(18)
        pilot = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*args):
                pass

            def respond(self, mime, body):
                self.send_response(200)
                self.send_header('Content-Type',mime)
                self.send_header('Cache-Control','no-store')
                self.send_header('Content-Length',str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                files = {'/':('index.html','text/html; charset=utf-8'),
                         '/control.js':('control.js','text/javascript'),
                         '/bori.mesh':('bori.mesh','application/octet-stream'),
                         '/model.js':('model.js','text/javascript'),
                         '/icon-192.png':('icon-192.png','image/png')}
                if self.path not in files:
                    return self.send_error(404)
                name, mime = files[self.path]
                self.respond(mime,(ROOT/name).read_bytes())

            def do_POST(self):
                if self.path != '/pilot' or self.headers.get('X-Bori') != token:
                    return self.send_error(403)
                try:
                    size = int(self.headers['Content-Length'])
                    if not 0 < size < 1024:
                        raise ValueError
                    data = json.loads(self.rfile.read(size))
                    state = pilot.receive(data)
                except (KeyError, ValueError, TypeError, OverflowError):
                    return self.send_error(400)
                if state is None:
                    return self.send_error(409)
                self.respond('application/json',json.dumps(state,allow_nan=False).encode())

        host = os.getenv('BORI_BIND','127.0.0.1')
        self.server = ThreadingHTTPServer((host, int(os.getenv('BORI_PORT','8090'))),Handler)
        threading.Thread(target=self.server.serve_forever,daemon=True).start()
        node.get_logger().info(f'Mobile {self.mode} • http://{host}:{self.server.server_port}/#{token}')

    def receive(self, data):
        axes = tuple(float(v) for v in data['axes'])
        if len(axes)!=3 or not all(abs(v)<=1 for v in axes):
            raise ValueError
        seq, owner = data['seq'], data['client']
        if not isinstance(seq,int) or not isinstance(owner,str) or not isinstance(data['action'],str):
            raise ValueError
        if data['speed'] not in ('Slow','Walk','Run') or type(data['enabled']) is not bool:
            raise ValueError
        now = time.monotonic()
        with self.lock:
            if owner != self.owner:
                if self.latest and now-self.latest[0]<.6:
                    return None
                self.owner, self.sequence = owner, -1
            if seq <= self.sequence:
                return None
            self.sequence = seq
            # A stop or loss of heartbeat must reach the physics thread even
            # when the next enabled packet arrives before its 40 ms callback.
            if not data['enabled'] or (self.latest and now-self.latest[0]>.3):
                self.stop_pending = True
            action = data['action']
            if self.latest and now-self.latest[0]<.3 and data['enabled'] and not action:
                action = self.latest[4]
            self.latest = (now, axes, data['speed'], data['enabled'], action if data['enabled'] else '')
            return self.state

    def stop(self):
        n = self.node
        self.axes = ZERO
        self.active = False
        if n.twist:
            n.twist.stop()
            return
        if hasattr(n,'ball'):
            n.spoken = None
            n.set_tracking(False)
        n.driving = False
        n.vel.publish(Twist())
        if n.gait.service_is_ready():
            n.gait.call_async(SetGait.Request(gait_filename='stop'))

    def command(self, name):
        n = self.node
        self.reply = ''
        if n.twist:
            if name == 'rest':
                n.twist.toggle_rest()
            elif name == 'replay' and n.look and n.tick>=240:
                n.twist.play()
            return
        if name in ('eyes_rest','eyes_wake'):
            if self.rest_client.service_is_ready():
                self.rest_client.call_async(SetBool.Request(data=name=='eyes_rest'))
            else:
                self.reply = 'Face node unavailable'
        elif name in ('sit','stand','shake','beg','jump','dance','lookup','dead'):
            if n.driving or getattr(getattr(n,'ball',None),'active',False):
                self.reply = 'Stop movement first'
                return
            result = n.trick(SetGait.Request(gait_filename='sit' if name=='dead' else name),SetGait.Response())
            self.reply = '' if result.result else result.info
            if result.result and name=='dead' and hasattr(n,'feedback'):
                n.feedback.publish(String(data='dead'))
        elif n.course:
            if name in [str(i) for i in range(1,12)] or name=='reset':
                n.reposition(n.station if name=='reset' else int(name))
        elif name=='stage':
            n.move_ball()
        elif name=='track':
            if not n.set_tracking(not n.ball.active):
                self.reply = 'Stand still on all four feet first'
        elif name in ('hello','listen','morning','quiet','speak','around','forward','back','left','right','strafe_left','strafe_right','walk','leave'):
            n.speech(String(data=name))
            self.reply = getattr(n,'notice','')

    def update(self, pos, quat):
        n = self.node
        now = time.monotonic()
        with self.lock:
            frame = self.latest
            if self.stop_pending:
                self.stop_pending = False
                frame = None
            elif frame:
                self.latest = (*frame[:4], '')
        if not frame or now-frame[0]>.3 or not frame[3]:
            if self.active:
                self.stop()
            self.reply = ''
        else:
            _, self.axes, self.speed, _, action = frame
            self.active = True
            if n.twist:
                n.joy_seen = True
                if n.look and n.twist.elapsed is not None and any(abs(v)>.12 for v in self.axes):
                    n.twist.stop()
                if not (n.look and n.twist.elapsed is not None):
                    n.twist.sample([self.axes[1],0,self.axes[2],0],now)
            if hasattr(n,'ball'):
                n.mic_until = now+.3
                if any(self.axes):
                    self.reply = ''
                    n.spoken = None
                    if n.ball.active:
                        n.set_tracking(False)
            if action and not any(self.axes):
                self.command(action)
        ball = getattr(n,'ball',None)
        tracking = bool(ball and ball.active)
        velocity = pb.getBaseVelocity(n.sim.robot)[0]
        state = dict(mode=self.mode,action=n.action or 'idle',face=self.face,guard=self.guard,
                     terrain=self.terrain,station=getattr(n,'station',0),reply=self.reply,
                     contacts=list(n.contact_msg.feet_stance),position=list(pos),
                     angles=[round(math.degrees(a),1) for a in pb.getEulerFromQuaternion(quat)],
                     speed=round(math.hypot(*velocity[:2])*100,1),allowed=round(self.authorized*100,1),
                     joints=[round(math.degrees(a),1) for a in n.joint_state.position],
                     names=list(n.joint_state.name),scan=self.scan,tick=n.tick,
                     tracking=tracking,ball=ball.result[0] if tracking else '',
                     image=base64.b64encode(getattr(ball,'jpeg',b'')).decode() if tracking else '')
        if tracking:
            state['action'] = 'tracking'
        elif not n.twist and n.driving and n.action in ('', 'sit'):
            state['action'] = 'crawl' if n.action == 'sit' else 'driving'
        if n.twist:
            state['action'] = 'rest' if n.twist.resting else 'look' if n.look and n.twist.elapsed is not None else 'twist'
        with self.lock:
            self.state = state
