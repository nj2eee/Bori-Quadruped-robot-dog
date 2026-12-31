"""Bori Mac relay with address refresh and paired LAN discovery."""
import hmac
import ipaddress
import os
import socket
import subprocess
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from urllib.parse import urlsplit

import mac_relay

PORT = 8092
PREFIX = b'Bori-v1:'
UTM = '/Applications/UTM.app/Contents/MacOS/utmctl'


def address(*cmd):
    result = subprocess.check_output(cmd, timeout=4, text=True, stderr=subprocess.DEVNULL)
    for line in result.splitlines():
        ip = ipaddress.ip_address(line.strip())
        if ip.version == 4 and ip.is_private and not ip.is_loopback and not ip.is_link_local:
            return str(ip)
    raise ValueError('No private IPv4 address')


def discover(server, key):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('', PORT))
        sock.settimeout(.5)
        while True:
            try:
                packet, peer = sock.recvfrom(128)
                if not server.current or not ipaddress.ip_address(peer[0]).is_private:
                    continue
                if len(packet)!=len(PREFIX)+24 or not packet.startswith(PREFIX):
                    continue
                proof = hmac.digest(key, packet + server.current.encode(), 'sha256')
                sock.sendto(proof, peer)
            except OSError:
                continue


def run(name, key):
    class Network:
        current = None
    network = Network()
    threading.Thread(target=discover,args=(network,key.encode()),daemon=True).start()
    server = None
    try:
        while True:
            try:
                mac = address('/usr/sbin/ipconfig','getifaddr',os.getenv('BORI_INTERFACE','en0'))
                guest = address(UTM,'ip-address',name)
            except (OSError, subprocess.SubprocessError, ValueError):
                mac = guest = None
            if network.current != mac:
                network.current = None
                if server:
                    server.shutdown()
                    server.server_close()
                    server = None
                if mac:
                    try:
                        server = ThreadingHTTPServer((mac,PORT),mac_relay.Relay)
                    except OSError:
                        time.sleep(3)
                        continue
                    server.key = key
                    from pathlib import Path
                    camera_file=Path.home()/'.bori-camera-key' if not os.getenv('BORI_CAMERA_KEY') else Path(os.environ['BORI_CAMERA_KEY'])
                    server.camera_key=camera_file.read_text().strip() if camera_file.exists() else None
                    server.vm = guest
                    threading.Thread(target=server.serve_forever,daemon=True).start()
                    network.current = mac
                    print(f'Bori relay listening on {mac}:{PORT}',flush=True)
                    try:
                        from pairing import generate
                        qr=Path.home()/'Bori-Pair.png'
                        generate(f'http://{mac}:{PORT}/#{key}',qr)
                        print(f'Scan this private pairing code in Bori: {qr}',flush=True)
                    except (ImportError,OSError,subprocess.SubprocessError):
                        print('QR unavailable. Check JAVA_HOME or use manual pairing.',flush=True)
            if server:
                server.vm = guest
            time.sleep(5)
    finally:
        if server:
            server.shutdown()
            server.server_close()


if __name__ == '__main__':
    import getpass
    link = urlsplit(getpass.getpass('Paste the simulator link (hidden): '))
    if link.port!=8090 or not link.fragment:
        sys.exit('Expected the complete VM pairing URL')
    run(sys.argv[1],link.fragment)
