#!/usr/bin/env python3
"""Read-only decoder for the SYD Dynamics TransducerM TM151 IMU stream (EasyProfile binary).

Never writes to the device: it only listens to what the IMU sends by default.
Frame layout (worked out from the live stream on 2026-12-05):
    AA 55 | len (1 byte, = payload length) | payload (len bytes) | 2-byte checksum
    payload: type (1) | device id (2) | 0x00 | timestamp (uint32, microseconds) | data
Types seen:
    0x23  roll, pitch, yaw (3 x float32, degrees)
    0x29  gyro x,y,z (rad/s), accel x,y,z (g), mag x,y,z (normalised) (9 x float32)
    0x16  status: float32 (temperature, deg C?), uint32 (flags?)
Each type arrives at ~50 Hz.

Usage:  python3 tools/imu_tm151_read.py [/dev/ttyACM1 or /dev/cart_imu] [seconds]
"""
import glob, math, struct, sys, time
import serial

port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob('/dev/cart_imu') or
                                              glob.glob('/dev/serial/by-id/*STM32_Virtual_ComPort*'))[0]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0

s = serial.Serial(port, 115200, timeout=0.1)
buf = b''
counts = {}
latest = {}
t0 = time.time()
next_print = t0 + 1.0
first_ts = {}

while time.time() - t0 < secs:
    buf += s.read(4096)
    while True:
        i = buf.find(b'\xaa\x55')
        if i < 0 or len(buf) < i + 3:
            buf = buf[max(i, 0):] if i >= 0 else buf[-1:]
            break
        n = buf[i + 2]
        end = i + 3 + n + 2
        if len(buf) < end:
            buf = buf[i:]
            break
        p = buf[i + 3:i + 3 + n]
        buf = buf[end:]
        if n < 8:
            continue
        typ = p[0]
        ts = struct.unpack_from('<I', p, 4)[0]
        data = p[8:]
        counts[typ] = counts.get(typ, 0) + 1
        first_ts.setdefault(typ, ts)
        if typ == 0x23 and len(data) >= 12:
            latest['rpy'] = struct.unpack_from('<3f', data)
        elif typ == 0x29 and len(data) >= 36:
            v = struct.unpack_from('<9f', data)
            latest['gyro'], latest['acc'], latest['mag'] = v[0:3], v[3:6], v[6:9]
        elif typ == 0x16 and len(data) >= 8:
            latest['status'] = struct.unpack_from('<fI', data)
        latest['ts'] = ts
    if time.time() >= next_print:
        next_print += 1.0
        el = time.time() - t0
        rates = ' '.join(f'0x{k:02x}:{v / el:.0f}Hz' for k, v in sorted(counts.items()))
        line = [time.strftime('%H:%M:%S'), rates]
        if 'rpy' in latest:
            line.append('rpy=(%.1f, %.1f, %.1f) deg' % latest['rpy'])
        if 'gyro' in latest:
            line.append('gyro=(%.3f, %.3f, %.3f) rad/s' % latest['gyro'])
            a = latest['acc']
            line.append('acc=(%.3f, %.3f, %.3f) g |a|=%.3f' % (*a, math.sqrt(sum(x * x for x in a))))
        if 'status' in latest:
            line.append('status=(%.1f, 0x%x)' % latest['status'])
        print('  '.join(line), flush=True)
s.close()
