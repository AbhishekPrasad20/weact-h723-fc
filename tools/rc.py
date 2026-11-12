"""Show what the radio receiver sends the board: every channel, the link
quality and any RC messages from ArduPilot. Each channel's lowest and highest
value are printed at the end, so moving every stick and switch while it runs
shows the full ranges.

Needs pyserial, so run it with Cygwin's python3 (COM6 is /dev/ttyS5):
    python3 rc.py /dev/ttyS5 [--secs 20]
"""
import argparse
import os
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'fusion'))
import record as R

SYS_STATUS, RC_CHANNELS = 1, 65
R.CRC_EXTRA.update({SYS_STATUS: 124, RC_CHANNELS: 118})
RC_RECEIVER = 1 << 16       # MAV_SYS_STATUS_SENSOR_RC_RECEIVER


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('port')
    ap.add_argument('--secs', type=float, default=20)
    args = ap.parse_args()

    link = R.Link(args.port)
    for msgid, interval_us in ((RC_CHANNELS, 100000), (SYS_STATUS, 500000)):
        link.command(R.MAV_CMD_SET_MESSAGE_INTERVAL, [msgid, interval_us])
        link.wait_ack(R.MAV_CMD_SET_MESSAGE_INTERVAL)

    lo, hi = {}, {}
    frames, health, shown = 0, None, 0
    end = time.time() + args.secs
    while time.time() < end:
        for msgid, pl in link.read():
            if msgid == 253:
                print('board says:', pl[1:51].rstrip(b'\0').decode(errors='replace'), flush=True)
            elif msgid == SYS_STATUS:
                present, enabled, healthy = struct.unpack('<III', pl.ljust(12, b'\0')[:12])
                health = (bool(present & RC_RECEIVER), bool(healthy & RC_RECEIVER))
            elif msgid == RC_CHANNELS:
                pl = pl.ljust(42, b'\0')
                ch = struct.unpack('<18H', pl[4:40])
                count, rssi = pl[40], pl[41]
                frames += 1
                for i in range(count):
                    lo[i] = min(lo.get(i, ch[i]), ch[i])
                    hi[i] = max(hi.get(i, ch[i]), ch[i])
                if time.time() - shown >= 1:
                    shown = time.time()
                    print('%2d ch  rssi %3s  ' % (count, rssi if rssi != 255 else '-')
                          + ' '.join('%4d' % v for v in ch[:8]), flush=True)

    for msgid in (RC_CHANNELS, SYS_STATUS):
        link.command(R.MAV_CMD_SET_MESSAGE_INTERVAL, [msgid, 0])
        link.wait_ack(R.MAV_CMD_SET_MESSAGE_INTERVAL)

    print('\n%d RC_CHANNELS messages' % frames)
    if health:
        print('receiver present %s, healthy %s' % health)
    for i in sorted(lo):
        print('ch%-2d %4d .. %4d' % (i + 1, lo[i], hi[i]))


if __name__ == '__main__':
    main()
