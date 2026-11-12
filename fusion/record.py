"""Record all three IMUs plus ArduPilot's EKF attitude to a CSV file.

Needs pyserial, so run it with Cygwin's python3 (COM6 is /dev/ttyS5):
    python3 record.py /dev/ttyS5 data/run.csv [--secs 30] [--rate 100] [--wait]
                      [--filter HZ]

The fastest --rate the board allows is 333 (one set every 3 ms; MAVLink
messages go out from a 400 Hz task and are sent in whole milliseconds).

The IMU values are ArduPilot's own: calibrated, rotated into the body frame
and low-pass filtered at INS_GYRO_FILTER / INS_ACCEL_FILTER, in mG and
mrad/s. With --wait nothing is kept until the board is picked up, apart from
the last 10 s of it sitting still (compare.py uses that to line the IMUs up);
then it records until the board has been moving for --secs in total. The
message rates are only changed until the
script exits or the board reboots. Mission Planner must be disconnected.
"""
import argparse
import collections
import struct
import sys
import time

import serial

# CRC_EXTRA of each MAVLink message read here
CRC_EXTRA = {22: 220, 27: 144, 30: 39, 77: 143, 116: 76, 129: 46, 253: 83}
RAW_IMU, SCALED_IMU2, SCALED_IMU3, ATTITUDE = 27, 116, 129, 30
MAV_CMD_SET_MESSAGE_INTERVAL = 511
FILTER_PARAMS = ('INS_GYRO_FILTER', 'INS_ACCEL_FILTER')
WAIT_LIMIT = 600            # seconds to wait for the board to be picked up
MOTION = 300                # mrad/s on any gyro axis counts as picked up
MOVING = 100                # mrad/s on any gyro axis counts as being moved
MOTION_LIMIT = 300          # seconds after pick up to collect --secs of motion


def x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


class Link:
    """Just enough MAVLink: send v1 frames, read v2 frames with a good CRC"""

    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05, write_timeout=1)
        self.buf = b''
        self.seq = 0

    def send(self, msgid, payload, crc_extra):
        hdr = bytes([len(payload), self.seq & 0xFF, 255, 190, msgid])
        self.seq += 1
        crc = x25(hdr + payload + bytes([crc_extra]))
        self.s.write(b'\xfe' + hdr + payload + struct.pack('<H', crc))

    def command(self, cmd, params):
        p = list(params) + [0] * (7 - len(params))
        self.send(76, struct.pack('<7fHBBB', *p, cmd, 1, 1, 0), 152)

    def read(self):
        """Return the (msgid, payload) of every complete frame received"""
        buf = self.buf + self.s.read(max(1, self.s.in_waiting))
        out, i = [], 0
        while True:
            i = buf.find(b'\xfd', i)
            if i < 0:
                self.buf = b''
                return out
            if len(buf) < i + 12:
                break
            ln = buf[i + 1]
            flen = 12 + ln + (13 if buf[i + 2] & 1 else 0)
            if len(buf) < i + flen:
                break
            msgid = int.from_bytes(buf[i + 7:i + 10], 'little')
            extra = CRC_EXTRA.get(msgid)
            crc = int.from_bytes(buf[i + 10 + ln:i + 12 + ln], 'little')
            if extra is None or x25(buf[i + 1:i + 10 + ln] + bytes([extra])) != crc:
                # not ours or not a real frame start: look again one byte on
                i += 1
                continue
            out.append((msgid, buf[i + 10:i + 10 + ln]))
            i += flen
        self.buf = buf[i:]
        return out

    def wait_ack(self, cmd, secs=1.5):
        end = time.time() + secs
        while time.time() < end:
            for msgid, pl in self.read():
                if msgid == 77:
                    c, res = struct.unpack('<HB', pl.ljust(3, b'\0')[:3])
                    if c == cmd:
                        return res
        return None

    def param(self, name, value=None):
        """Read a parameter, or set (and save) it when a value is given"""
        for _ in range(3):
            if value is None:
                self.send(20, struct.pack('<hBB16s', -1, 1, 1, name.encode()), 214)
            else:
                self.send(23, struct.pack('<fBB16sB', value, 1, 1, name.encode(), 9), 168)
            end = time.time() + 1.5
            while time.time() < end:
                for msgid, pl in self.read():
                    pl = pl.ljust(25, b'\0')
                    if msgid == 22 and pl[8:24].rstrip(b'\0').decode(errors='replace') == name:
                        return struct.unpack('<f', pl[:4])[0]
        sys.exit('no reply reading %s' % name)


def set_rates(link, interval_us):
    """interval_us 0 puts the board's default rate back"""
    for msgid in (RAW_IMU, SCALED_IMU2, SCALED_IMU3, ATTITUDE):
        for _ in range(3):
            link.command(MAV_CMD_SET_MESSAGE_INTERVAL, [msgid, interval_us])
            if link.wait_ack(MAV_CMD_SET_MESSAGE_INTERVAL) == 0:
                break
        else:
            print('warning: board did not accept the rate for message %d' % msgid)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port')
    ap.add_argument('out')
    ap.add_argument('--secs', type=float, default=30)
    ap.add_argument('--rate', type=float, default=100)
    ap.add_argument('--wait', action='store_true')
    ap.add_argument('--filter', type=float,
                    help='IMU low-pass filter in Hz while recording, put back afterwards')
    args = ap.parse_args()

    link = Link(args.port)
    trim_x, trim_y = link.param('AHRS_TRIM_X'), link.param('AHRS_TRIM_Y')
    old = {}
    try:
        if args.filter:
            # ArduPilot picks these up straight away, no reboot needed
            for name in FILTER_PARAMS:
                old[name] = link.param(name)
                link.param(name, args.filter)
        set_rates(link, int(1e6 / args.rate))
        rows = record(link, args)
    finally:
        set_rates(link, 0)
        for name, value in old.items():
            print('%s back to %g' % (name, link.param(name, value)))
        link.s.close()
    if not rows:
        sys.exit('nothing recorded')

    with open(args.out, 'w') as f:
        f.write('# WeAct H723 three IMU recording, %s\n' % time.strftime('%Y-%m-%d %H:%M:%S'))
        f.write('# IMU accel in mG, gyro in mrad/s, body frame FRD; EKF attitude in rad\n')
        f.write('# trim_x %.7g\n# trim_y %.7g\n# rate_hz %g\n' % (trim_x, trim_y, args.rate))
        if args.filter:
            f.write('# imu_filter_hz %g\n' % args.filter)
        names = ['t_us'] + ['%s%d%s' % (k, n, ax) for n in (1, 2, 3)
                            for k in 'ag' for ax in 'xyz'] + ['att_ms', 'roll', 'pitch', 'yaw']
        f.write(','.join(names) + '\n')
        for r in rows:
            f.write(','.join(str(v) for v in r[:20]) + ',%.6f,%.6f,%.6f\n' % r[20:])

    t = [r[0] for r in rows]
    gaps = [b - a for a, b in zip(t, t[1:])]
    print('wrote %d rows over %.1f s (%.1f Hz, longest gap %.0f ms) to %s' % (
        len(rows), (t[-1] - t[0]) / 1e6, (len(t) - 1) / ((t[-1] - t[0]) / 1e6),
        max(gaps) / 1e3, args.out))


def record(link, args):
    """Rows of t_us, IMU1, IMU2, IMU3 (6 values each), latest ATTITUDE.
    Without --wait this records for --secs. With --wait it keeps the last
    10 s before the board is picked up, then goes on until the board has
    spent --secs moving, so a knock that sets it off doesn't end the test"""
    keep = collections.deque(maxlen=int(10 * args.rate)) if args.wait else []
    rows = None if args.wait else keep
    cur, att, last_us = None, None, None
    moved, picked = 0.0, None
    start = shown = time.time()
    stop = None if args.wait else start + args.secs
    if args.wait:
        print('waiting for the board to be picked up...', flush=True)
    while True:
        now = time.time()
        if stop is not None and now > stop:
            return list(rows)
        if picked is None and stop is None and now > start + WAIT_LIMIT:
            print('the board was never picked up')
            return []
        if picked is not None and stop is None and now > picked + MOTION_LIMIT:
            print('only %.0f s of motion in %d s, keeping that' % (moved, MOTION_LIMIT))
            return list(rows)
        for msgid, pl in link.read():
            if msgid == RAW_IMU:
                v = struct.unpack('<Q6h', pl.ljust(26, b'\0')[:20])
                # the three IMU messages go out together, so a new RAW_IMU
                # means the last set is finished
                if cur is not None and None not in cur and att is not None:
                    (keep if rows is None else rows).append(tuple(cur[0] + cur[1] + cur[2]) + att)
                cur = [list(v), None, None]
                fastest = max(abs(g) for g in v[4:7])
                if picked is not None:
                    if fastest > MOVING:
                        moved += (v[0] - last_us) / 1e6
                    if stop is None and moved >= args.secs:
                        stop = now + 3
                        print('got %.0f s of motion, stopping' % moved, flush=True)
                elif rows is None and fastest > MOTION:
                    rows = list(keep)
                    picked = now
                    print('picked up, recording until it has moved for %.0f s' % args.secs,
                          flush=True)
                last_us = v[0]
            elif msgid in (SCALED_IMU2, SCALED_IMU3) and cur is not None:
                cur[1 if msgid == SCALED_IMU2 else 2] = list(
                    struct.unpack('<I6h', pl.ljust(22, b'\0')[:16])[1:])
            elif msgid == ATTITUDE:
                ms, roll, pitch, yaw = struct.unpack('<I3f', pl.ljust(28, b'\0')[:16])
                att = (ms, roll, pitch, yaw)
            elif msgid == 253:
                print('board says:', pl[1:51].rstrip(b'\0').decode(errors='replace'), flush=True)
        if now - shown > 5:
            shown = now
            n = len(rows) if rows is not None else len(keep)
            print('  %.0f s, %d rows, moving for %.0f s' % (now - start, n, moved), flush=True)


if __name__ == '__main__':
    main()
