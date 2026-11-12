"""What the IMUs do sitting still: level, noise, and how the gyro bias wanders.
Takes a recording of the board left alone, either a .bin log or a CSV from
record.py:
    python static.py data/static2.bin
    python static.py data/static2.csv

- level: roll and pitch from each accel and from the EKF
- noise density of each IMU against the BMI160 datasheet, split into each
  IMU's own noise and real shaking the same way as compare.py
- Allan deviation of each gyro and of the average of three: angle random
  walk (the noise) and bias instability (the slowest wander that can't be
  averaged away), the two numbers gyro datasheets compete on
- yaw drift of the filters and of the EKF, since with no compass yaw is
  only the gyro added up
Saves the Allan plot to out/<name>_allan.png.
"""
import os
import sys

import numpy as np

import compare as C
import filters as F

# BMI160 datasheet, typical
DATASHEET_GYRO = 0.007          # deg/s/sqrt(Hz)
DATASHEET_ACCEL = 180           # ug/sqrt(Hz)


def psd(x, fs, band):
    """Welch power spectral density per axis, the median over a flat band"""
    n = 2048 if fs > 500 else 256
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
    total and of its own: the spectrum of the difference between two IMUs is
    the sum of their own spectra, since shaking they all feel cancels"""
    p12, p13, p23 = (psd(xs[i] - xs[j], fs, band) for i, j in ((0, 1), (0, 2), (1, 2)))
    own = [np.clip(v, 0, None) for v in ((p12 + p13 - p23) / 2, (p12 + p23 - p13) / 2,
                                         (p13 + p23 - p12) / 2)]
    total = [psd(x, fs, band) for x in xs] + [psd(sum(xs) / 3, fs, band)]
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


def main():
    path = sys.argv[1]
    t, gyros, accels, ekf, meta = C.load(path)

    # an even clock for the spectra and Allan: 1 kHz for raw logs, 100 Hz
    # for the USB stream. The few log holes get filled straight across,
    # harmless when nothing moves
    fs = 1000.0 if path.lower().endswith('.bin') else 100.0
    grid = np.arange(0, t[-1], 1 / fs)

    def even(xs):
        return [np.column_stack([np.interp(grid, t, x[:, k]) for k in range(3)]) for x in xs]
    gyros, accels = even(gyros), even(accels)
    ekf = [np.interp(grid, t, e) for e in ekf]
    secs = grid[-1]
    print('%s: %.0f s at %.0f Hz' % (os.path.basename(path), secs, fs))

    fastest = np.degrees(np.abs(sum(gyros) / 3).max(axis=1))
    moved = np.flatnonzero(fastest > 3)
    if len(moved) > 0.1 * fs:
        print('  warning: the board moved (over 3 deg/s) for %.1f s, first at %.1f s; '
              'everything below is spoilt by that' % (len(moved) / fs, grid[moved[0]]))
    elif len(moved):
        print('  a bump at %.1f s (%d ms over 3 deg/s), too short to matter' % (
            grid[moved[0]], 1000 * len(moved) / fs))

    print('\nlevel: EKF roll %+.2f, pitch %+.2f deg (trimmed, as the HUD shows)' % (
        np.degrees(np.mean(ekf[0])), np.degrees(np.mean(ekf[1]))))
    for n in range(3):
        a = accels[n].mean(axis=0)
        r, p = F.tilt_from_accel(a)
        print('  IMU%d accel alone: roll %+.2f, pitch %+.2f deg, |g| %.4f g' % (
            n + 1, np.degrees(r), np.degrees(p), np.linalg.norm(a) / F.GRAVITY))

    band = (5, 50) if fs > 500 else (1, 8)
    print('\nnoise density %g-%g Hz, per axis X Y Z (datasheet typical %.3f deg/s/rtHz, %d ug/rtHz):'
          % (band[0], band[1], DATASHEET_GYRO, DATASHEET_ACCEL))
    gt, go = densities(gyros, fs, band)
    with_accel = fs < 500 or meta.get('raw_accel')
    if with_accel:
        at, ao = densities(accels, fs, band)
    print('  source    gyro total / own noise, deg/s/rtHz           %s' % (
        'accel own noise, ug/rtHz' if with_accel else '(accel only at 25 Hz in this log)'))
    for n, name in enumerate(('IMU1', 'IMU2', 'IMU3', 'average')):
        accel = np.round(ao[n] / F.GRAVITY * 1e6).astype(int) if with_accel else ''
        print('  %-8s  %-22s / %-22s  %s' % (
            name, np.round(np.degrees(gt[n]), 4), np.round(np.degrees(go[n]), 4), accel))

    taus = np.logspace(np.log10(5 / fs), np.log10(secs / 4), 40)
    sources = {'IMU%d' % (n + 1): gyros[n] for n in range(3)}
    sources['average'] = sum(gyros) / 3
    curves = {name: allan(g, fs, taus) for name, g in sources.items()}
    k1 = np.argmin(np.abs(taus - 1))
    print('\ngyro Allan deviation over %.0f s, mean of the 3 axes:' % secs)
    print('  source    angle random walk   bias instability   bias change, first to last 10 s')
    for name, c in curves.items():
        c = np.degrees(c).mean(axis=1)
        g = sources[name]
        ten = int(10 * fs)
        drift = np.degrees(g[-ten:].mean(axis=0) - g[:ten].mean(axis=0)) * 3600
        print('  %-8s  %6.3f deg/rt(h)      %5.1f deg/h        %s deg/h' % (
            name, c[k1] * 60, c.min() / 0.664 * 3600, np.round(drift, 1)))

    print('\nyaw drift over the %.0f s (no compass, so it is all gyro):' % secs)
    print('  EKF            %+7.2f deg' % np.degrees(ekf[2][-1] - ekf[2][0]))
    trim = F.euler_to_dcm(meta.get('trim_x', 0), meta.get('trim_y', 0), 0).T
    rot = F.alignment([a.mean(axis=0) for a in accels])
    avg_g = sum(g @ R.T for g, R in zip(gyros, rot)) / 3
    avg_a = sum(a @ R.T for a, R in zip(accels, rot)) / 3
    for fname, cls in F.FILTERS.items():
        rpy, _ = C.run(cls, grid, avg_g, avg_a, ekf[2][0], trim)
        print('  %-14s %+7.2f deg  (average of the 3 IMUs)' % (fname, np.degrees(rpy[-1, 2] - rpy[0, 2])))

    plot(path, taus, curves)


def plot(path, taus, curves):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 6))
    for name, c in curves.items():
        ax.loglog(taus, np.degrees(c).mean(axis=1) * 3600, lw=2.5 if name == 'average' else 1.2,
                  label=name)
    ax.set_xlabel('averaging time (s)')
    ax.set_ylabel('Allan deviation (deg/h)')
    ax.set_title('%s: gyro Allan deviation, mean of 3 axes' % os.path.basename(path))
    ax.grid(True, which='both', alpha=0.3)
    ax.legend()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
    os.makedirs(out, exist_ok=True)
    png = os.path.join(out, os.path.splitext(os.path.basename(path))[0] + '_allan.png')
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    print('plot saved to %s' % png)


if __name__ == '__main__':
    main()
