"""Record every raw gyro sample to the board's SD card for a set time, then
download the log. Made for still recordings that static.py analyses.

It sets LOG_BITMASK=129 (attitude every loop, IMU at 25 Hz) and
INS_RAW_LOG_OPT=2 (every raw gyro sample), logs with LOG_DISARMED=1 for
--secs, then puts all three parameters back as they were. --bitmask and
--raw-opt change the first two: --bitmask 262273 --raw-opt 0 logs every
IMU (the merged one too) each loop instead of the raw gyros, which is what
mergecheck.py needs.
Needs pyserial, so run it with Cygwin's python3 (COMn is /dev/ttyS(n-1)):
    python3 sdrecord.py /dev/ttyS8 data/h743_static.bin --secs 300
Mission Planner must be disconnected, and nothing may touch the board.
"""
import argparse
import time

import logdl
from record import Link



def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('port')
    ap.add_argument('out')
    ap.add_argument('--secs', type=float, default=300)
    ap.add_argument('--bitmask', type=int, default=129)
    ap.add_argument('--raw-opt', type=int, default=2)
    args = ap.parse_args()
    settings = {'LOG_BITMASK': args.bitmask, 'INS_RAW_LOG_OPT': args.raw_opt}

    link = Link(args.port)
    saved = {name: link.param(name) for name in list(settings) + ['LOG_DISARMED']}
    try:
        for name, value in settings.items():
            link.param(name, value)
        before = logdl.list_logs(link)
        link.param('LOG_DISARMED', 1)
        print('logging for %.0f s, keep the board still' % args.secs, flush=True)
        end = time.time() + args.secs
        while time.time() < end:
            link.read()             # keep the USB buffer drained
            left = end - time.time()
            if int(left) % 30 == 0:
                print('  %.0f s to go' % left, flush=True)
                time.sleep(1)
            time.sleep(0.05)
    finally:
        link.param('LOG_DISARMED', saved['LOG_DISARMED'])
        for name in settings:
            link.param(name, saved[name])
        print('parameters put back: %s' % saved, flush=True)

    time.sleep(2)                   # let the board close the log file
    logs = logdl.list_logs(link)
    new = sorted(set(logs) - set(before))
    if not new:
        raise SystemExit('no new log on the card')
    lid = new[-1]
    print('downloading log %d, %.1f MB' % (lid, logs[lid] / 1e6), flush=True)
    data, secs = logdl.download(link, lid, logs[lid])
    with open(args.out, 'wb') as f:
        f.write(data)
    print('wrote %s in %.0f s (%.0f kB/s)' % (args.out, secs, len(data) / 1e3 / secs))


if __name__ == '__main__':
    main()
