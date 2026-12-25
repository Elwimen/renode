#!/usr/bin/env python3
"""A small USB/IP client (protocol as in the Linux kernel's Documentation/usb/usbip_protocol.rst),
to talk to the simulated H4 through Renode's USB/IP server without root or the usbip tools.

  usbip_client.py [--host 127.0.0.1] [--port 3240] list
  usbip_client.py [...] shell "version" "help"      import the device, configure it, run commands

On a PC with the usbip tools, `sudo usbip attach -r 127.0.0.1 -b <busid>` gives the real thing:
/dev/ttyACM* for the shell. This script does the same requests by hand.
NanoVNA-H4 Renode simulation. GPLv3 or later (nanovna-h4/LICENSE).
"""
import argparse
import socket
import struct
import sys
import time

VERSION = 0x0111


def recv_exact(s, n):
    b = b''
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c:
            raise IOError('connection closed')
        b += c
    return b


def parse_device(b):
    path = b[0:256].split(b'\0')[0].decode()
    busid = b[256:288].split(b'\0')[0].decode()
    busnum, devnum, speed = struct.unpack('>III', b[288:300])
    vid, pid, bcd = struct.unpack('>HHH', b[300:306])
    cls, sub, proto, cfg, ncfg, nif = b[306:312]
    return dict(path=path, busid=busid, busnum=busnum, devnum=devnum, speed=speed, vid=vid, pid=pid,
                bcd=bcd, cls=cls, sub=sub, proto=proto, cfg=cfg, ncfg=ncfg, nif=nif)


def devlist(host, port):
    s = socket.create_connection((host, port))
    s.sendall(struct.pack('>HHI', VERSION, 0x8005, 0))
    ver, code, status, ndev = struct.unpack('>HHII', recv_exact(s, 12))
    devs = []
    for _ in range(ndev):
        d = parse_device(recv_exact(s, 312))
        d['interfaces'] = [tuple(recv_exact(s, 4)[:3]) for _ in range(d['nif'])]
        devs.append(d)
    s.close()
    return devs


class Device:
    def __init__(self, host, port, busid):
        self.s = socket.create_connection((host, port))
        self.s.settimeout(20)
        self.s.sendall(struct.pack('>HHI', VERSION, 0x8003, 0) + busid.encode().ljust(32, b'\0'))
        ver, code, status = struct.unpack('>HHI', recv_exact(self.s, 8))
        if status != 0:
            raise IOError('import refused, status %d' % status)
        self.info = parse_device(recv_exact(self.s, 312))
        self.devid = (self.info['busnum'] << 16) | self.info['devnum']
        self.seq = 0

    def submit(self, ep, direction_in, length, setup=b'\0' * 8, data=b''):
        self.seq += 1
        hdr = struct.pack('>IIIII', 1, self.seq, self.devid, 1 if direction_in else 0, ep)
        # transfer flags: URB_DIR_IN, as Linux sends it (Renode takes the direction from here)
        hdr += struct.pack('>IIIII', 0x200 if direction_in else 0, length if direction_in else len(data), 0, 0, 0) + setup
        self.s.sendall(hdr + (b'' if direction_in else data))
        r = recv_exact(self.s, 48)
        cmd, seq, devid, direction, rep_ep, status, actual = struct.unpack('>IIIIIiI', r[:28])
        body = recv_exact(self.s, actual) if direction_in and actual else b''
        return status, body

    def control(self, rtype, req, value, index, length, data=b''):
        setup = struct.pack('<BBHHH', rtype, req, value, index, length)
        return self.submit(0, (rtype & 0x80) != 0, length, setup, data)


def find_cdc(cfg):
    i, cls, comm, data_in, data_out = 0, None, 0, None, None
    while i + 1 < len(cfg) and cfg[i]:
        if cfg[i + 1] == 4:
            cls = cfg[i + 5]
            if cls == 2:
                comm = cfg[i + 2]
        elif cfg[i + 1] == 5 and cls == 0x0A:
            a = cfg[i + 2]
            if a & 0x80:
                data_in = a & 0xF
            else:
                data_out = a & 0xF
        i += cfg[i]
    return comm, data_in, data_out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=3240)
    ap.add_argument('what', choices=['list', 'shell'])
    ap.add_argument('commands', nargs='*')
    a = ap.parse_args()

    devs = devlist(a.host, a.port)
    if a.what == 'list':
        for d in devs:
            print('%s  %04x:%04x  class %02x  %d interface(s) %s' % (d['busid'], d['vid'], d['pid'], d['cls'], d['nif'], d['interfaces']))
        return 0
    if not devs:
        print('no device exported')
        return 1
    dev = Device(a.host, a.port, devs[0]['busid'])
    st, cfg = dev.control(0x80, 6, 0x0200, 0, 255)
    comm, ep_in, ep_out = find_cdc(cfg)
    dev.control(0x00, 9, 1, 0, 0)
    dev.control(0x21, 0x20, 0, comm, 7, struct.pack('<IBBB', 115200, 0, 0, 8))
    dev.control(0x21, 0x22, 3, comm, 0)
    out = b''
    for c in [''] + a.commands:
        if c:
            dev.submit(ep_out, False, 0, data=(c + '\r').encode())
        deadline = time.time() + 5
        while time.time() < deadline:
            st, b = dev.submit(ep_in, True, 64)
            out += b
            if out.rstrip().endswith(b'ch>'):
                break
        sys.stdout.write(out.decode(errors='replace').replace('\r', ''))
        out = b''
    print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
