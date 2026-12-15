#!/usr/bin/env python3
"""Fake ESP32 bucket controller (same protocol as firmware/esp32_bucket) on a pseudo-terminal.
   python3 fake_esp32.py /tmp/esp32     -> bucket_driver -p port:=/tmp/esp32"""
import os
import pty
import sys
import time
import tty

STROKE_S, SERVO_DEG_S = 4.0, 90.0


def main():
    link = sys.argv[1] if len(sys.argv) > 1 else '/tmp/esp32'
    master, slave = pty.openpty()
    tty.setraw(slave)
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(os.ttyname(slave), link)
    os.set_blocking(master, False)
    pos, target, servo, servo_t, last_rx = 0.0, None, 90.0, 90.0, 0.0
    buf, last, last_tx = b'', time.monotonic(), 0.0
    print('fake ESP32 on %s' % link, flush=True)
    while True:
        time.sleep(0.01)
        now = time.monotonic()
        dt, last = now - last, now
        try:
            buf += os.read(master, 1024)
        except BlockingIOError:
            pass
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            s = line.decode().strip()
            last_rx = now
            if s.startswith('L'):
                target = float(s[1:])
            elif s.startswith('T'):
                servo_t = float(s[1:])
            elif s == 'S':
                target = None
        moving = False
        if target is not None and now - last_rx < 1.0 and abs(target - pos) > 15:
            pos += (1 if target > pos else -1) * 1000 * dt / STROKE_S
            moving = True
        step = SERVO_DEG_S * dt
        servo = servo_t if abs(servo_t - servo) <= step else servo + (step if servo_t > servo else -step)
        moving = moving or abs(servo_t - servo) > 0.5
        if now - last_tx > 0.1:
            last_tx = now
            os.write(master, ('ST %d %.1f %d 1\n' % (pos, servo, 1 if moving else 0)).encode())


if __name__ == '__main__':
    main()
