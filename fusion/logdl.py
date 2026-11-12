"""Download a log from the board's SD card over USB.

Needs pyserial, so run it with Cygwin's python3:
    python3 logdl.py /dev/ttyS5 data/run.bin [--id N]
    python3 logdl.py /dev/ttyS5 --erase
Without --id it takes the newest log. --erase deletes every log on the card
(only the numbered log files: the parameters, also on the card, stay).
Mission Planner must be disconnected.
"""
import argparse
import struct
import sys
import time

from record import CRC_EXTRA, Link

CRC_EXTRA.update({118: 56, 120: 134})
CHUNK = 90          # bytes of log in each LOG_DATA message


def list_logs(link):
    """{log id: size in bytes}"""
    # LOG_REQUEST_LIST, all of them
    link.send(117, struct.pack('<HHBB', 0, 0xFFFF, 1, 1), 128)
    logs, end = {}, time.time() + 3
    while time.time() < end:
        for msgid, pl in link.read():
            if msgid == 118:
                _, size, lid, num, _ = struct.unpack('<IIHHH', pl.ljust(14, b'\0')[:14])
                if num == 0:
                    return {}
                logs[lid] = size
                if len(logs) == num:
                    return logs
    return logs


def request(link, lid, ofs, count):
    # LOG_REQUEST_DATA
    link.send(119, struct.pack('<IIHBB', ofs, count, lid, 1, 1), 116)


def download(link, lid, size):
    data = bytearray(size)
    have = bytearray((size + CHUNK - 1) // CHUNK)
    got = 0
    request(link, lid, 0, 0xFFFFFFFF)
    start = shown = last_data = progress = time.time()
    while got < len(have):
        if time.time() - progress > 20:
            sys.exit('download stalled at %.1f of %.1f MB' % (got * CHUNK / 1e6, size / 1e6))
        for msgid, pl in link.read():
            if msgid != 120:
                continue
            ofs, i, count, chunk = struct.unpack('<IHB90s', pl.ljust(97, b'\0')[:97])
            if i != lid or ofs % CHUNK or ofs >= size:
                continue
            data[ofs:ofs + count] = chunk[:count]
            if not have[ofs // CHUNK]:
                have[ofs // CHUNK] = 1
                got += 1
                progress = time.time()
            last_data = time.time()
        now = time.time()
        if now - last_data > 1:
            # the stream stopped with pieces missing: ask again for the
            # first missing run of chunks
            first = have.index(0)
            run = first
            while run < len(have) and not have[run]:
                run += 1
            request(link, lid, first * CHUNK, (run - first) * CHUNK)
            last_data = now
        if now - shown > 3:
            shown = now
            print('  %.1f of %.1f MB, %.0f kB/s' % (got * CHUNK / 1e6, size / 1e6,
                                                   got * CHUNK / 1e3 / (now - start)), flush=True)
    # LOG_REQUEST_END
    link.send(122, struct.pack('<BB', 1, 1), 203)
    return bytes(data), time.time() - start


def erase(link):
    before = len(list_logs(link))
    # LOG_ERASE. The board deletes the files one by one in the background
    link.send(121, struct.pack('<BB', 1, 1), 237)
    end = time.time() + 60
    while time.time() < end:
        time.sleep(2)
        left = len(list_logs(link))
        if left == 0:
            print('erased %d logs' % before)
            return
    sys.exit('%d logs still on the card after a minute' % left)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port')
    ap.add_argument('out', nargs='?')
    ap.add_argument('--id', type=int)
    ap.add_argument('--erase', action='store_true')
    args = ap.parse_args()

    link = Link(args.port)
    if args.erase:
        erase(link)
        return
    if not args.out:
        sys.exit('give a file to save the log to, or --erase')
    logs = list_logs(link)
    if not logs:
        sys.exit('no logs on the card')
    lid = args.id if args.id is not None else max(logs)
    if lid not in logs:
        sys.exit('no log %d, the card has %s' % (lid, sorted(logs)))
    print('downloading log %d, %.1f MB' % (lid, logs[lid] / 1e6), flush=True)
    data, secs = download(link, lid, logs[lid])
    with open(args.out, 'wb') as f:
        f.write(data)
    print('wrote %s in %.0f s (%.0f kB/s)' % (args.out, secs, len(data) / 1e3 / secs))


if __name__ == '__main__':
    main()
