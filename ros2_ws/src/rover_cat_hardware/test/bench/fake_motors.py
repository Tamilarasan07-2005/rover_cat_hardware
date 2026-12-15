#!/usr/bin/env python3
"""Fake RobStride RS01 x4 on a python-can bus: answers like the motors robot_drive_node expects.
Bench test without the robot:   python3 fake_motors.py --interface udp_multicast --channel 239.74.163.2
(the drive node then needs -p interface:=udp_multicast -p channel:=239.74.163.2)"""
import argparse
import math
import struct
import threading
import time

import can

P_MAX, V_MAX, T_MAX = 4 * math.pi, 44.0, 17.0


def f2u(x, lo, hi):
    return int(max(0, min(65535, (x - lo) * 65535.0 / (hi - lo))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--interface', default='udp_multicast')
    ap.add_argument('--channel', default='239.74.163.2')
    ap.add_argument('--ids', default='1,2,3,4')
    a = ap.parse_args()
    bus = can.Bus(interface=a.interface, channel=a.channel)
    ids = [int(x) for x in a.ids.split(',')]
    ref = {m: 0.0 for m in ids}
    ang = {m: 0.0 for m in ids}
    run = {m: False for m in ids}
    lock = threading.Lock()

    def rx():
        while True:
            msg = bus.recv(0.1)
            if msg is None or not msg.is_extended_id:
                continue
            comm, mid = (msg.arbitration_id >> 24) & 0x1F, msg.arbitration_id & 0xFF
            if mid not in ids:
                continue
            with lock:
                if comm == 3:
                    run[mid] = True
                elif comm == 4:
                    run[mid] = False
                    ref[mid] = 0.0
                elif comm == 18:
                    idx, _, val = struct.unpack('<HHf', bytes(msg.data[:8]))
                    if idx == 0x700A:
                        ref[mid] = val

    threading.Thread(target=rx, daemon=True).start()
    last = time.monotonic()
    print('fake motors %s on %s %s' % (ids, a.interface, a.channel), flush=True)
    while True:
        time.sleep(0.01)
        now = time.monotonic()
        dt, last = now - last, now
        for m in ids:
            with lock:
                v = ref[m] if run[m] else 0.0
                ang[m] += v * dt
                pos = (ang[m] + P_MAX) % (2 * P_MAX) - P_MAX
                state = 2 if run[m] else 0
            arb = (2 << 24) | (state << 22) | (0 << 16) | (m << 8) | 0xFF
            data = struct.pack('>HHHH', f2u(pos, -P_MAX, P_MAX), f2u(v, -V_MAX, V_MAX), f2u(0.5, -T_MAX, T_MAX), 300)
            bus.send(can.Message(arbitration_id=arb, data=data, is_extended_id=True))


if __name__ == '__main__':
    main()
