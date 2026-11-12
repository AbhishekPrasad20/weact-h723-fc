"""Save all of the board's parameters to a file, or write a saved file back.

This board keeps its parameters on the microSD card, so a new or dead card
means factory defaults: keep a backup. Needs pyserial (Cygwin python3):
    python3 params.py /dev/ttyS5 save ../params/weact-h723.param
    python3 params.py /dev/ttyS5 load ../params/weact-h723.param
The file is Mission Planner's NAME,VALUE format, so Mission Planner can
load it too. Loading only writes the values that differ; reboot after, then
load again to catch parameters that only appear once a feature is enabled.
Mission Planner must be disconnected.
"""
import struct
import sys
import time

import serial

# counters the board keeps for itself, not settings
SKIP = ('STAT_', 'FORMAT_VERSION')
PARAM_VALUE = 22
INT_TYPES = range(1, 9)          # MAV_PARAM_TYPE UINT8 .. INT64


def x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


class Link:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05, write_timeout=1)
        self.buf, self.seq = b'', 0

    def send(self, msgid, payload, crc_extra):
        hdr = bytes([len(payload), self.seq & 0xFF, 255, 190, msgid])
        self.seq += 1
        crc = x25(hdr + payload + bytes([crc_extra]))
        self.s.write(b'\xfe' + hdr + payload + struct.pack('<H', crc))

    def param_values(self):
        """(name, value, type, index, count) of each PARAM_VALUE received"""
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
            crc = int.from_bytes(buf[i + 10 + ln:i + 12 + ln], 'little')
            if msgid != PARAM_VALUE or x25(buf[i + 1:i + 10 + ln] + bytes([220])) != crc:
                i += 1
                continue
            value, count, index, name, typ = struct.unpack(
                '<fHH16sB', buf[i + 10:i + 10 + ln].ljust(25, b'\0'))
            out.append((name.rstrip(b'\0').decode(errors='replace'), value, typ, index, count))
            i += flen
        self.buf = buf[i:]
        return out


def fetch_all(link):
    """{name: (value, type)} for every parameter on the board"""
    got, count = {}, None
    link.send(21, struct.pack('<BB', 1, 1), 159)          # PARAM_REQUEST_LIST
    for attempt in range(5):
        quiet = time.time()
        while time.time() - quiet < 1.5:
            for name, value, typ, index, n in link.param_values():
                count = n
                got[index] = (name, value, typ)
                quiet = time.time()
        if count is not None and len(got) >= count:
            break
        # ask again, one at a time, for any the stream missed
        for index in sorted(set(range(count or 0)) - set(got)):
            link.send(20, struct.pack('<hBB16s', index, 1, 1, b''), 214)
    if count is None:
        sys.exit('no parameters from the board')
    if len(got) < count:
        sys.exit('only got %d of %d parameters' % (len(got), count))
    return {name: (value, typ) for name, value, typ in got.values()}


def text(value, typ):
    return '%d' % value if typ in INT_TYPES else '%.9g' % value


def save(link, path):
    params = fetch_all(link)
    with open(path, 'w', newline='\n') as f:
        for name in sorted(params):
            f.write('%s,%s\n' % (name, text(*params[name])))
    print('saved %d parameters to %s' % (len(params), path))


def load(link, path):
    wanted = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith('#'):
                name, value = line.split(',')[:2]
                if not name.startswith(SKIP):
                    wanted[name] = float(value)
    now = fetch_all(link)
    missing = sorted(n for n in wanted if n not in now)
    # compare as the 32 bit floats the board stores
    f32 = lambda v: struct.unpack('<f', struct.pack('<f', v))[0]
    todo = {n: v for n, v in wanted.items() if n in now and f32(v) != f32(now[n][0])}
    print('%d parameters in the file, %d differ from the board' % (len(wanted), len(todo)))
    failed = []
    for name, value in sorted(todo.items()):
        for _ in range(3):
            link.send(23, struct.pack('<fBB16sB', value, 1, 1, name.encode(), now[name][1]), 168)
            end = time.time() + 1
            echo = None
            while time.time() < end and echo is None:
                for n, v, *_ in link.param_values():
                    if n == name:
                        echo = v
            if echo is not None and f32(echo) == f32(value):
                print('  %s = %s' % (name, text(value, now[name][1])))
                break
        else:
            failed.append(name)
    if failed:
        print('could not set: %s' % ', '.join(failed))
    if missing:
        print('%d not on the board yet (reboot and load again): %s' % (
            len(missing), ', '.join(missing[:20]) + (' ...' if len(missing) > 20 else '')))


def main():
    if len(sys.argv) != 4 or sys.argv[2] not in ('save', 'load'):
        sys.exit(__doc__)
    link = Link(sys.argv[1])
    (save if sys.argv[2] == 'save' else load)(link, sys.argv[3])


if __name__ == '__main__':
    main()
