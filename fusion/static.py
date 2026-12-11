"""What the IMUs do sitting still: level, noise, and how the gyro bias wanders.
Takes one or more recordings of a board left alone, each a .bin log or a CSV
from record.py. Give several to compare chips; their Allan curves share one
plot:
    python static.py data/static2.bin
    python static.py data/h743_static.bin data/static2.bin

- level: roll and pitch from each accel and from the EKF
- noise density of each IMU against its datasheet. With three IMUs it is
  also split into each IMU's own noise and real shaking, the same way as
  compare.py
- Allan deviation of each gyro (and of the average when there are several):
  angle random walk (the noise) and bias instability (the slowest wander
  that can't be averaged away), the two numbers gyro datasheets compete on
- heading drift: the yaw gyro added up after taking off the bias seen in the
  first 10 s, the way ArduPilot calibrates the gyros at boot. With no
  compass, that is how fast yaw wanders
- yaw drift of the filters and of the EKF
Saves the Allan plot to out/<name>_allan.png, or out/allan_compare.png for
several recordings.
"""
import os
import sys

import numpy as np

import compare as C
import filters as F

# chip name, datasheet typical gyro (deg/s/rtHz) and accel (ug/rtHz) noise
# density, by the device type in the gyro ID. The H743 runs its LSM6DSO on
# ArduPilot's ASM330 driver, so it logs as an ASM330
CHIPS = {0x09: ('BMI160', 0.007, 180),
         0x3F: ('LSM6DSO', 0.0038, 70)}
UNKNOWN = ('IMU', None, None)


def psd(x, fs, band):
    """Welch power spectral density per axis, the median over a flat band"""
    n = 4096 if fs > 2000 else 2048 if fs > 500 else 256
    w = np.hanning(n)
    total, count = 0, 0
    for i in range(0, len(x) - n + 1, n // 2):
        seg = x[i:i + n] - x[i:i + n].mean(axis=0)
        X = np.fft.rfft(seg * w[:, None], axis=0)
        total = total + 2 * np.abs(X)**2 / (fs * np.sum(w**2))
        count += 1
    f = np.fft.rfftfreq(n, 1 / fs)
    keep = (f >= band[0]) & (f <= band[1])
    return np.median(total[keep] / count, axis=0)


def densities(xs, fs, band):
    """Noise density (units/sqrt(Hz)) of each IMU and of the average, in
    total and of its own. The own noise needs three IMUs: the spectrum of
    the difference between two IMUs is the sum of their own spectra, since
    shaking they all feel cancels. With fewer it is None"""
    n = len(xs)
    total = [psd(x, fs, band) for x in xs]
    if n > 1:
        total.append(psd(sum(xs) / n, fs, band))
    if n != 3:
        return [np.sqrt(v) for v in total], None
    p12, p13, p23 = (psd(xs[i] - xs[j], fs, band) for i, j in ((0, 1), (0, 2), (1, 2)))
    own = [np.clip(v, 0, None) for v in ((p12 + p13 - p23) / 2, (p12 + p23 - p13) / 2,
                                         (p13 + p23 - p12) / 2)]
    return [np.sqrt(v) for v in total], [np.sqrt(v) for v in own + [sum(own) / 9]]


def allan(rate, fs, taus):
    """Overlapping Allan deviation of a rate signal, per axis"""
    theta = np.concatenate([np.zeros((1, rate.shape[1])), np.cumsum(rate, axis=0) / fs])
    out = []
    for tau in taus:
        m = int(round(tau * fs))
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        out.append(np.sqrt(np.mean(d**2, axis=0) / 2) / tau)
    return np.array(out)


def analyse(path):
    """Print the report for one recording; return its chip name and its
    Allan curves {source name: deviation per tau and axis} with their taus"""
    t, gyros, accels, ekf, meta = C.load(path)
    n = len(gyros)
    chips = [CHIPS.get(d, UNKNOWN) for d in meta.get('devtypes', [])] or [UNKNOWN] * n
    chip = chips[0][0] if len({c[0] for c in chips}) == 1 else 'mixed'

    # an even clock for the spectra and Allan. A raw log holds every sample
    # the IMU made on its own steady clock, but the board stamps each FIFO
    # burst with nearly one time, so the samples are taken as evenly spaced
    # at their average rate. The USB stream is resampled to 100 Hz. The few
    # log holes are already bridged, harmless when nothing moves
    if path.lower().endswith('.bin'):
        fs = float(np.round((len(t) - 1) / t[-1], -1))
        grid = np.arange(len(t)) / fs
    else:
        fs = 100.0
        grid = np.arange(0, t[-1], 1 / fs)

        def even(xs):
            return [np.column_stack([np.interp(grid, t, x[:, k]) for k in range(3)]) for x in xs]
        gyros, accels = even(gyros), even(accels)
        ekf = [np.interp(grid, t, e) for e in ekf]
    secs = grid[-1]
    print('%s: %d x %s, %.0f s at %.0f Hz' % (os.path.basename(path), n, chip, secs, fs))

    # judged on the gyro smoothed over 50 ms: raw samples carry enough high
    # frequency noise (over 1 deg/s rms on the LSM6DSO) to cross 3 deg/s alone
    width = max(1, int(0.05 * fs))
    smooth = np.column_stack([np.convolve(c, np.ones(width) / width, mode='same')
                              for c in (sum(gyros) / n).T])
    fastest = np.degrees(np.abs(smooth - np.median(smooth, axis=0)).max(axis=1))
    moved = np.flatnonzero(fastest > 3)
    if len(moved) > 0.1 * fs:
        print('  warning: the board moved (over 3 deg/s) for %.1f s, first at %.1f s; '
              'everything below is spoilt by that' % (len(moved) / fs, grid[moved[0]]))
    elif len(moved):
        print('  a bump at %.1f s (%d ms over 3 deg/s), too short to matter' % (
            grid[moved[0]], 1000 * len(moved) / fs))

    print('\nlevel: EKF roll %+.2f, pitch %+.2f deg (trimmed, as the HUD shows)' % (
        np.degrees(np.mean(ekf[0])), np.degrees(np.mean(ekf[1]))))
    for k in range(n):
        a = accels[k].mean(axis=0)
        r, p = F.tilt_from_accel(a)
        print('  IMU%d accel alone: roll %+.2f, pitch %+.2f deg, |g| %.4f g' % (
            k + 1, np.degrees(r), np.degrees(p), np.linalg.norm(a) / F.GRAVITY))

    names = ['IMU%d' % (k + 1) for k in range(n)] + (['average'] if n > 1 else [])
    band = (5, 50) if fs > 500 else (1, 8)
    sheet = chips[0]
    print('\nnoise density %g-%g Hz, per axis X Y Z (%s datasheet typical %s deg/s/rtHz, %s ug/rtHz):'
          % (band[0], band[1], sheet[0], sheet[1], sheet[2]))
    gt, go = densities(gyros, fs, band)
    with_accel = fs < 500 or meta.get('raw_accel')
    if with_accel:
        at, ao = densities(accels, fs, band)
        accel_noise = ao if ao is not None else at
    print('  source    gyro %s, deg/s/rtHz          %s' % (
        'total / own noise' if go is not None else 'noise',
        'accel %s noise, ug/rtHz' % ('own' if go is not None else 'total') if with_accel
        else '(accel only at 25 Hz in this log)'))
    for k, name in enumerate(names):
        accel = np.round(accel_noise[k] / F.GRAVITY * 1e6).astype(int) if with_accel else ''
        gyro = np.round(np.degrees(gt[k]), 4)
        if go is not None:
            gyro = '%-22s / %-22s' % (gyro, np.round(np.degrees(go[k]), 4))
        print('  %-8s  %-47s %s' % (name, gyro, accel))

    taus = np.logspace(np.log10(5 / fs), np.log10(secs / 4), 40)
    sources = dict(zip(names, gyros + ([sum(gyros) / n] if n > 1 else [])))
    curves = {name: allan(g, fs, taus) for name, g in sources.items()}
    k1 = np.argmin(np.abs(taus - 1))
    ten = int(10 * fs)
    print('\ngyro Allan deviation over %.0f s, mean of the 3 axes:' % secs)
    print('  source    angle random walk   bias instability   bias change, first to last 10 s')
    for name, c in curves.items():
        c = np.degrees(c).mean(axis=1)
        g = sources[name]
        drift = np.degrees(g[-ten:].mean(axis=0) - g[:ten].mean(axis=0)) * 3600
        print('  %-8s  %6.3f deg/rt(h)      %5.1f deg/h        %s deg/h' % (
            name, c[k1] * 60, c.min() / 0.664 * 3600, np.round(drift, 1)))

    print('\nheading drift, yaw gyro bias taken off from the first 10 s (as at boot):')
    marks = [m for m in (60, 120, 300, 600) if m < secs] + [secs]
    print('  source    ' + '   '.join('after %3.0f s' % m for m in marks))
    for name, g in sources.items():
        yaw = np.cumsum(g[:, 2] - g[:ten, 2].mean()) / fs
        print('  %-8s  ' % name + '   '.join('%+9.2f deg' % np.degrees(yaw[int(m * fs) - 1])
                                            for m in marks))

    print('\nyaw drift over the %.0f s (no compass, so it is all gyro):' % secs)
    print('  EKF            %+7.2f deg' % np.degrees(ekf[2][-1] - ekf[2][0]))
    trim = F.euler_to_dcm(meta.get('trim_x', 0), meta.get('trim_y', 0), 0).T
    rot = F.alignment([a.mean(axis=0) for a in accels])
    avg_g, avg_a = F.combine(gyros, accels, rot)
    for fname, cls in F.FILTERS.items():
        rpy, _ = C.run(cls, grid, avg_g, avg_a, ekf[2][0], trim)
        print('  %-14s %+7.2f deg%s' % (fname, np.degrees(rpy[-1, 2] - rpy[0, 2]),
                                        '  (average of the %d IMUs)' % n if n > 1 else ''))
    print()
    return chip, taus, curves


def plot(paths, results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 6))
    for path, (chip, taus, curves) in zip(paths, results):
        for name, c in curves.items():
            label = '%s %s' % (chip, name) if len(paths) > 1 else name
            ax.loglog(taus, np.degrees(c).mean(axis=1) * 3600, label=label,
                      lw=2.5 if name in ('average', 'IMU1') and (len(curves) == 1 or name == 'average')
                      else 1.2)
    ax.set_xlabel('averaging time (s)')
    ax.set_ylabel('Allan deviation (deg/h)')
    title = ' vs '.join(os.path.basename(p) for p in paths)
    ax.set_title('%s: gyro Allan deviation, mean of 3 axes' % title)
    ax.grid(True, which='both', alpha=0.3)
    ax.legend()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
    os.makedirs(out, exist_ok=True)
    name = (os.path.splitext(os.path.basename(paths[0]))[0] + '_allan.png' if len(paths) == 1
            else 'allan_compare.png')
    png = os.path.join(out, name)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    print('plot saved to %s' % png)


def main():
    paths = sys.argv[1:]
    if not paths:
        sys.exit(__doc__)
    results = [analyse(p) for p in paths]
    plot(paths, results)


if __name__ == '__main__':
    main()
