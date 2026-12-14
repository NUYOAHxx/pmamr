"""Probe host/container file and Unix socket sharing without running ROS or Isaac."""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import secrets
import socket
import tempfile


def probe(role, parent):
    parent = parent.resolve(strict=True)
    root = Path(__file__).resolve().parents[1]
    fingerprint = sha256()
    for path in (root, parent):
        fingerprint.update(os.fsencode(path) + b'\0')
    manifest = root / 'SHA256SUMS'
    if manifest.exists():
        fingerprint.update(manifest.read_bytes())
    fingerprint.update((root / 'vehicle_core/course.py').read_bytes())
    private = parent / 'mrp-check'
    address = private / 'io.sock'
    if len(os.fsencode(address)) >= 100:
        raise ValueError('Choose a shorter shared run path')
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as link:
        link.settimeout(90)
        if role == 'host':
            private.mkdir(mode=0o700)
            try:
                link.bind(str(address))
                link.listen(1)
                print('Waiting for container at', address, flush=True)
                with link.accept()[0] as peer:
                    peer.settimeout(10)
                    token = secrets.token_bytes(32)
                    peer.sendall(token)
                    if peer.recv(32, socket.MSG_WAITALL) != sha256(token + fingerprint.digest()).digest():
                        raise ValueError('Different project path, run path or bundle')
                    peer.sendall(b'OK')
            finally:
                address.unlink(missing_ok=True)
                private.rmdir()
        else:
            with tempfile.TemporaryFile(dir=private) as stream:
                stream.write(b'write probe')
            link.connect(str(address))
            token = link.recv(32, socket.MSG_WAITALL)
            link.sendall(sha256(token + fingerprint.digest()).digest())
            if link.recv(2, socket.MSG_WAITALL) != b'OK':
                raise ValueError('Host did not confirm shared paths')
        print('PASS', role, 'uid', os.getuid(), 'project', root, 'runs', parent)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('role', choices=('host', 'container'))
    parser.add_argument('run_parent', type=Path)
    args = parser.parse_args()
    probe(args.role, args.run_parent)
