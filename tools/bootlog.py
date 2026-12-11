"""Reboot the board and catch the text it prints while starting up, such as
sensor driver messages ("ASM330: unexpected acc/gyro WHOAMI 0x00"). Those are
printed before MAVLink is running, so a ground station never shows them.

It sets BRD_BOOT_DELAY so the start-up waits long enough for this script to
reopen the USB port, then puts BRD_BOOT_DELAY back to 0 at the end.
Needs pyserial, so run it with Cygwin's python3 (COMn is /dev/ttyS(n-1)):
    python3 bootlog.py /dev/ttyS8 [--secs 20]
Mission Planner must be disconnected.
"""
import argparse
import os
import re
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'fusion'))
import record as R

MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246
BOOT_DELAY_MS = 5000


def reopen(port, secs=20):
    """Wait for the board's USB port to come back after a reboot"""
    end = time.time() + secs
    while time.time() < end:
        try:
            return serial.Serial(port, 115200, timeout=0.05)
        except (serial.SerialException, OSError):
            time.sleep(0.1)
    sys.exit('the board did not come back on %s' % port)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('port')
    ap.add_argument('--secs', type=float, default=20)
    args = ap.parse_args()

    link = R.Link(args.port)
    link.param('BRD_BOOT_DELAY', BOOT_DELAY_MS)
    link.command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [1])
    link.s.close()
    time.sleep(1.5)       # let the port drop before trying to reopen it

    s = reopen(args.port)
    raw = b''
    end = time.time() + args.secs
    while time.time() < end:
        raw += s.read(4096)
    s.close()

    # the start-up text is plain ASCII between the binary MAVLink frames
    lines = re.findall(rb'[\x20-\x7e\r\n\t]{8,}', raw)
    text = b''.join(lines).decode()
    print('--- start-up text ---')
    for line in text.splitlines():
        if re.search(r'[A-Za-z]{3}', line):
            print(line.strip())

    link = R.Link(args.port)
    link.param('BRD_BOOT_DELAY', 0)
    print('--- BRD_BOOT_DELAY set back to 0 ---')


if __name__ == '__main__':
    main()
