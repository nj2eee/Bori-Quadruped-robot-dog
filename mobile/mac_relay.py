"""Forward only the simulator's four mobile HTTP routes on a trusted private LAN."""
import http.client
import ipaddress
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

class Relay(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def do_GET(self):
        if self.path not in ('/','/control.js','/icon-192.png','/bori.mesh','/model.js'):
            return self.send_error(404)
        self.forward(None)

    def do_POST(self):
        if self.headers.get('X-Bori')!=self.server.key:
            return self.send_error(403)
        if self.path in ('/frame','/off') and getattr(self.server,'camera_key',None):
            if not self.server.vm:
                return self.send_error(503)
            conn=http.client.HTTPConnection(str(self.server.vm),8093,timeout=1.2)
            try:
                conn.request('GET',self.path,headers={'X-Camera':self.server.camera_key})
                response=conn.getresponse()
                data=response.read()
                self.send_response(response.status)
                self.send_header('Content-Type','image/jpeg')
                self.send_header('Content-Length',str(len(data)))
                self.send_header('Cache-Control','no-store')
                self.end_headers()
                self.wfile.write(data)
            except OSError:
                self.send_error(502)
            finally:
                conn.close()
            return
        if self.path!='/pilot':
            return self.send_error(403)
        length=self.headers.get('Content-Length','')
        if not length.isdigit() or not 0<int(length)<1024:
            return self.send_error(400)
        self.forward(self.rfile.read(int(length)))

    def forward(self,body):
        if not self.server.vm:
            return self.send_error(503)
        conn=http.client.HTTPConnection(str(self.server.vm),8090,timeout=2)
        try:
            conn.request(self.command,self.path,body,{'X-Bori':self.server.key} if body else {})
            response=conn.getresponse()
            data=response.read()
            self.send_response(response.status)
            self.send_header('Content-Type',response.getheader('Content-Type'))
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            self.send_error(502)
        finally:
            conn.close()


if __name__ == '__main__':
    if len(sys.argv)!=3:
        sys.exit('Usage: python3 mac_relay.py MAC_WIFI_IP http://VM_IP:8090/#PAIRING_CODE')
    bind=ipaddress.IPv4Address(sys.argv[1])
    target=urlsplit(sys.argv[2])
    vm=ipaddress.IPv4Address(target.hostname)
    if not (bind.is_private and vm.is_private and target.port==8090 and target.fragment):
        sys.exit('Use private addresses and the complete simulator link on port 8090.')


    with ThreadingHTTPServer((str(bind),8090),Relay) as server:
        server.key = target.fragment
        server.vm = vm
        print(f'Open http://{bind}:8090/#{target.fragment} on your phone. Ctrl+C stops sharing.')
        server.serve_forever()
