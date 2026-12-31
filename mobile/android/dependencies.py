"""Fetch the exact offline speech dependencies used in the signed release."""
from pathlib import Path
from hashlib import sha256
from tempfile import NamedTemporaryFile
from urllib.request import urlopen
import os

ROOT = Path(__file__).resolve().parent / 'speech'
MAVEN = 'https://repo.maven.apache.org/maven2/'
ARTIFACTS = [
    ('jna.aar', MAVEN+'net/java/dev/jna/jna/5.18.1/jna-5.18.1.aar',
     '7f053e3ec99e14dd71259c82c1c8a02738d64a13c31226b2acc170f3060951e0'),
    ('vosk.aar', MAVEN+'com/alphacephei/vosk-android/0.3.75/vosk-android-0.3.75.aar',
     'ab2f8b91ac8051561aa325546b35fed9a68b36b8121bac5c6fb927525c4adfad'),
    ('local-english.zip', 'https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip',
     '30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498'),
]

def ensure(name, url, expected):
    dest = ROOT/name
    if dest.is_file() and sha256(dest.read_bytes()).hexdigest() == expected:
        return
    with NamedTemporaryFile(dir=ROOT,delete=False) as temp:
        path = Path(temp.name)
        try:
            digest = sha256()
            with urlopen(url,timeout=90) as stream:
                while chunk := stream.read(1024*1024):
                    temp.write(chunk)
                    digest.update(chunk)
            if digest.hexdigest() != expected:
                raise ValueError('Checksum mismatch for '+name)
            temp.close()
            os.replace(path,dest)
        finally:
            path.unlink(missing_ok=True)

if __name__ == '__main__':
    for item in ARTIFACTS:
        ensure(*item)
