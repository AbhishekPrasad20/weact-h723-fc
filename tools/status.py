"""Show what the board says about itself: flight state, which sensors are
present and healthy, the IMU readings, attitude, and every message the board
sends while this runs, including its pre-arm check failures.

Needs pyserial, so run it with Cygwin's python3 (COMn is /dev/ttyS(n-1)):
    python3 status.py /dev/ttyS8 [--secs 12]
Mission Planner must be disconnected.
"""
import argparse
import math
import os
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'fusion'))
import record as R

HEARTBEAT, SYS_STATUS, RAW_IMU, ATTITUDE, STATUSTEXT = 0, 1, 27, 30, 253
R.CRC_EXTRA.update({HEARTBEAT: 50, SYS_STATUS: 124})
MAV_CMD_RUN_PREARM_CHECKS = 401

SENSORS = [(0, 'gyro'), (1, 'accel'), (2, 'compass'), (3, 'baro'), (5, 'GPS'),
           (15, 'motor outputs'), (16, 'RC receiver'), (21, 'AHRS'),
           (24, 'logging'), (25, 'battery'), (28, 'pre-arm checks')]
STATES = ['uninit', 'boot', 'calibrating', 'standby', 'active', 'critical',
          'emergency', 'poweroff', 'terminating']
PARAMS = ('INS_ACC_ID', 'INS_GYR_ID', 'INS_ACC2_ID', 'FRAME_CLASS',
          'SERIAL4_PROTOCOL', 'RC_OPTIONS', 'LOG_BACKEND_TYPE')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('port')
    ap.add_argument('--secs', type=float, default=12)
    args = ap.parse_args()

    link = R.Link(args.port)
    rates = ((SYS_STATUS, 500000), (RAW_IMU, 200000), (ATTITUDE, 200000))
    for msgid, interval_us in rates:
        link.command(R.MAV_CMD_SET_MESSAGE_INTERVAL, [msgid, interval_us])
        link.wait_ack(R.MAV_CMD_SET_MESSAGE_INTERVAL, 0.5)

    for name in PARAMS:
        try:
            print('%-17s %g' % (name, link.param(name)))
        except SystemExit:
            print('%-17s (no reply)' % name)

    link.command(MAV_CMD_RUN_PREARM_CHECKS, [])
    hb = sys_status = imu = att = None
    texts = []
    end = time.time() + args.secs
    while time.time() < end:
        for msgid, pl in link.read():
            if msgid == HEARTBEAT:
                hb = pl.ljust(9, b'\0')
            elif msgid == SYS_STATUS:
                sys_status = struct.unpack('<III', pl.ljust(31, b'\0')[:12])
            elif msgid == RAW_IMU:
                imu = struct.unpack('<Q9h', pl.ljust(26, b'\0')[:26])
            elif msgid == ATTITUDE:
                att = struct.unpack('<I6f', pl.ljust(28, b'\0')[:28])
            elif msgid == STATUSTEXT:
                text = pl.ljust(51, b'\0')[1:51].rstrip(b'\0').decode(errors='replace')
                texts.append(text)
                print('board says: %s' % text)

    for msgid, _ in rates:
        link.command(R.MAV_CMD_SET_MESSAGE_INTERVAL, [msgid, 0])
        link.wait_ack(R.MAV_CMD_SET_MESSAGE_INTERVAL, 0.5)

    print()
    if hb is None:
        print('no heartbeat: the board is not talking MAVLink on this port')
        return
    base_mode, state = hb[6], hb[7]
    print('state %s, %s' % (STATES[state] if state < len(STATES) else state,
                            'ARMED' if base_mode & 128 else 'disarmed'))
    if sys_status:
        present, enabled, healthy = sys_status
        for bit, name in SENSORS:
            if present & (1 << bit):
                ok = 'ok' if healthy & (1 << bit) else 'NOT HEALTHY'
                print('  %-15s %s%s' % (name, ok, '' if enabled & (1 << bit) else ' (not enabled)'))
            else:
                print('  %-15s not present' % name)
    if imu:
        ax, ay, az, gx, gy, gz = imu[1:7]
        print('accel %d %d %d mG (|a| %.0f), gyro %d %d %d mrad/s'
              % (ax, ay, az, math.sqrt(ax * ax + ay * ay + az * az), gx, gy, gz))
    else:
        print('no RAW_IMU received')
    if att:
        print('roll %.1f, pitch %.1f, yaw %.1f deg'
              % tuple(math.degrees(a) for a in att[1:4]))


if __name__ == '__main__':
    main()
