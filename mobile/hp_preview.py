"""Private UTM camera helper. No image is stored on disk."""
import glob
import hmac
import os
from pathlib import Path
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

def serve(secret):
    import cv2
    frame = None
    requested = 0.
    lock = threading.Condition()

    def camera():
        nonlocal frame
        while True:
            with lock:
                lock.wait_for(lambda:time.monotonic()-requested<1)
            devices = glob.glob('/dev/v4l/by-id/*HP*Webcam*1300*video-index0')
            if not devices:
                time.sleep(.5)
                continue
            cap = cv2.VideoCapture(devices[0],cv2.CAP_V4L2)
            try:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH,320)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT,240)
                cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
                while cap.isOpened() and time.monotonic()-requested<1:
                    ok,img = cap.read()
                    if not ok:
                        break
                    ok,buf = cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,68])
                    if ok:
                        with lock:
                            frame = (time.monotonic(),buf.tobytes())
                            lock.notify_all()
                    time.sleep(.065)
            finally:
                cap.release()
                with lock:
                    frame = None
            time.sleep(.15)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):
            pass
        def do_GET(self):
            nonlocal requested,frame
            if not hmac.compare_digest(self.headers.get('X-Camera','').encode(), secret):
                return self.send_error(403)
            with lock:
                if self.path=='/off':
                    requested=0.
                    frame=None
                    data=b''
                elif self.path=='/frame':
                    requested=time.monotonic()
                    lock.notify_all()
                    lock.wait_for(lambda:frame and time.monotonic()-frame[0]<.6,timeout=.65)
                    if not frame or time.monotonic()-frame[0]>.6:
                        return self.send_error(503)
                    data=frame[1]
                else:
                    return self.send_error(404)
            self.send_response(200)
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Type','image/jpeg')
            self.send_header('Content-Length',str(len(data)))
            self.end_headers()
            self.wfile.write(data)
    server=ThreadingHTTPServer(('',8093),Handler)
    threading.Thread(target=camera,daemon=True).start()
    server.serve_forever()

if __name__=='__main__':
    secret=Path(os.environ.get('BORI_CAMERA_KEY',Path.home()/'.bori-camera-key')).read_bytes().strip()
    if len(secret)<32:
        raise ValueError('Missing camera key')
    if os.getuid()==0:
        raise SystemExit('Run as an unprivileged user with access to the webcam.')
    serve(secret)
