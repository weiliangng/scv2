"""Replay synthetic legacy telemetry to a local dashboard UDP listener only."""
import argparse
import socket
import time
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('file',type=Path)
    p.add_argument('--port',type=int,default=14551)
    p.add_argument('--speed',type=float,default=1.0)
    args=p.parse_args()
    if args.speed <= 0: p.error('--speed must be positive')
    print('SYNTHETIC TELEMETRY -> 127.0.0.1:',args.port,flush=True)
    start=time.monotonic()
    with args.file.open() as file, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        for index,line in enumerate(file):
            if not line.startswith('T1,'): raise ValueError('Expected a synthetic T1 export')
            delay=start+index*.01/args.speed-time.monotonic()
            if delay>0: time.sleep(delay)
            sock.sendto(line.encode('ascii'),('127.0.0.1',args.port))


if __name__=='__main__': main()
