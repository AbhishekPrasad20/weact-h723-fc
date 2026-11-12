"""Read ArduPilot .bin (DataFlash) logs.

Every message starts with 0xA3 0x95 and a type byte. FMT messages (type 128)
describe the other types: name, length, field types and column names, so
the log explains itself and this works for any message.

    log = read('data/run.bin', ['ACC', 'GYR', 'ATT'])
    log['ATT']['Roll']        # numpy array, one value per message
"""
import struct

import numpy as np

# DataFlash field type letters to struct codes. The scaled ones (c, C, e, E
# are x100, L is degrees x1e7) are returned as the stored integers.
CODES = {'b': 'b', 'B': 'B', 'h': 'h', 'H': 'H', 'i': 'i', 'I': 'I', 'f': 'f',
         'd': 'd', 'n': '4s', 'N': '16s', 'Z': '64s', 'c': 'h', 'C': 'H',
         'e': 'i', 'E': 'I', 'L': 'i', 'M': 'B', 'q': 'q', 'Q': 'Q',
         'a': '32h', 'g': 'e'}
HEAD = b'\xa3\x95'
FMT = 128


def read(path, wanted):
    """{message name: {column name: numpy array}} for the wanted messages"""
    with open(path, 'rb') as f:
        data = f.read()
    formats = {FMT: ('FMT', struct.Struct('<BB4s16s64s'), 89, None)}
    rows = {name: [] for name in wanted}
    i, n = 0, len(data)
    while i + 3 <= n:
        if data[i:i + 2] != HEAD or data[i + 2] not in formats:
            # not a message start (a torn write, say): find the next one
            i = data.find(HEAD, i + 1)
            if i < 0:
                break
            continue
        name, st, length, _ = formats[data[i + 2]]
        if i + length > n:
            break
        values = st.unpack_from(data, i + 3)
        if name == 'FMT':
            typ, ln, nm, fm, cols = values
            fm = fm.rstrip(b'\0').decode()
            formats[typ] = (nm.rstrip(b'\0').decode(),
                            struct.Struct('<' + ''.join(CODES[c] for c in fm)), ln,
                            cols.rstrip(b'\0').decode().split(','))
        elif name in rows:
            rows[name].append(values)
        i += length

    columns = {f[0]: f[3] for f in formats.values() if f[3]}
    out = {}
    for name, vals in rows.items():
        if not vals:
            continue
        cols = list(zip(*vals))
        out[name] = {c: np.array(v) for c, v in zip(columns[name], cols)}
    return out


def params(log):
    """{parameter name: last value} from a log read with 'PARM' wanted"""
    p = log.get('PARM', {})
    return {k.rstrip(b'\0').decode(): v for k, v in zip(p.get('Name', []), p.get('Value', []))}
