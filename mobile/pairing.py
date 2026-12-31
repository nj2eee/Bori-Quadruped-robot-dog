"""Render a local, private QR with the decoder bundled in Bori."""
import os
import subprocess
from pathlib import Path

def generate(url, destination):
    root=Path(__file__).resolve().parent
    java=Path(os.environ.get('JAVA_HOME','/usr'))/'bin/java'
    result=subprocess.run([str(java) if java.exists() else 'java','-Djava.awt.headless=true',
        '-cp',str(root/'android/zxing-core-3.5.3.jar'),str(root/'Pairing.java')],
        input=url.encode(),stdout=subprocess.PIPE,check=True,timeout=20)
    import tempfile
    with tempfile.NamedTemporaryFile(dir=destination.parent,delete=False) as tmp:
        tmp.write(result.stdout)
    os.replace(tmp.name,destination)

if __name__=='__main__':
    import sys
    generate(sys.stdin.readline().strip(),Path(sys.argv[1]))
