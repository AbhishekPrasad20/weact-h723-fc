"""Merge three IMUs into one virtual IMU, offline, on a raw log
(INS_RAW_LOG_OPT 2, every sample of every IMU). Compares one IMU on its own,
the mean of all three, the per-axis median, and a voted mean: the mean of all
three unless one disagrees with the others, then the mean of the other two.

It works the way firmware would at the end of each 400 Hz loop. Per IMU it
takes the 20 Hz low-passed gyro (what the rate controller flies on) and the
average rate over the loop (the EKF's delta angle / dt), then merges them.
Faults are added to the raw samples of one IMU, and their effect is the
merged output with the fault minus the same output without it.

    python imufuse.py data/h743_3imu_sepgnd2.bin [--plot out/imufuse.png]
"""
import argparse

import numpy as np
from scipy import signal

import dflog

K = 6.0      # vote out an IMU that disagrees by more than K x the usual disagreement
TAU = 1.0    # seconds over which the usual disagreement is tracked
LSB = 0.070  # LSM6DSO at 2000 dps: deg/s per count, so one flipped bit 8 is 17.9 deg/s


def load(path):
    log = dflog.read(path, ['GYR', 'IMU', 'PARM'])
    params = {}
    if 'PARM' in log:
        for n, v in zip(log['PARM']['Name'], log['PARM']['Value']):
            params[n.rstrip(b'\0').decode()] = v
    imus = []
    for i in np.unique(log['GYR']['I']):
        g, a = log['GYR'], log['IMU']     # raw logs hold every gyro sample, but accel only
        kg, ka = g['I'] == i, a['I'] == i   # as the firmware's filtered 25 Hz IMU messages
        imus.append({
            'tg': g['SampleUS'][kg] / 1e6,
            'gyr': np.degrees(np.column_stack([g[c][kg] for c in ('GyrX', 'GyrY', 'GyrZ')])),
            'acc': np.column_stack([a[c][ka] for c in ('AccX', 'AccY', 'AccZ')]),
        })
    return imus, params


def at_loop(t, x, ticks, fc, loop_dt):
    """Per loop tick: the latest low-passed value, the average over the loop,
    and whether the loop had enough samples (logging drops some)"""
    dt = np.diff(t)
    fs = 1 / dt[dt < 0.01].mean()     # FIFO bursts make single gaps uneven; logging drops make some long
    b, a = signal.butter(2, fc, fs=fs)
    zi = signal.lfilter_zi(b, a)[:, None] * x[0]
    lp = signal.lfilter(b, a, x, axis=0, zi=zi)[0]
    i1 = np.searchsorted(t, ticks, side='right')
    i0 = np.searchsorted(t, ticks - loop_dt, side='right')
    cs = np.vstack([np.zeros((1, 3)), np.cumsum(x, axis=0)])
    n = i1 - i0
    avg = (cs[i1] - cs[i0]) / np.maximum(n, 1)[:, None]
    return lp[np.maximum(i1 - 1, 0)], avg, n >= 0.5 * fs * loop_dt


def ewma(x, n):
    a = 1 / n
    return signal.lfilter([a], [1, a - 1], x, zi=[(1 - a) * x[:int(n)].mean()])[0]


def voted(X, loop_hz):
    """X is (ticks, 3 IMUs, 3 axes). The mean, except when one IMU is further
    from the median than K x the usual spread, then the other two"""
    med = np.median(X, axis=1)
    d = np.linalg.norm(X - med[:, None, :], axis=2)
    usual = np.sort(d, axis=1)[:, 1]        # the middle one: a single bad IMU can't raise it
    spread = np.sqrt(ewma(usual**2, TAU * loop_hz))
    spread = np.concatenate([[spread[0]], spread[:-1]])   # judge each loop on the spread so far
    worst = d.argmax(axis=1)
    rows = np.arange(len(X))
    bad = d[rows, worst] > K * np.maximum(spread, 1e-6)
    out = X.mean(axis=1)
    out[bad] = (X[bad].sum(axis=1) - X[rows[bad], worst[bad]]) / 2
    return out, bad, worst


def merge(X, loop_hz):
    out = {'IMU%d' % (i + 1): X[:, i] for i in range(X.shape[1])}
    out['mean'] = X.mean(axis=1)
    out['median'] = np.median(X, axis=1)
    out['voted'], bad, worst = voted(X, loop_hz)
    return out, bad, worst


def arw(rate, loop_hz):
    """Angle random walk, deg/rt(h), from Allan deviation at 1 s"""
    theta = np.concatenate([np.zeros((1, 3)), np.cumsum(rate, axis=0) / loop_hz])
    m = int(loop_hz)
    d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
    return np.sqrt(np.mean(d**2, axis=0) / 2).mean() * 60


def run(imus, ticks, loop_hz, fc, fault=None):
    """Low-passed gyro and loop-average gyro per IMU at each tick, with an
    optional fault applied to the raw samples first"""
    lps, avgs, oks = [], [], []
    for k, m in enumerate(imus):
        x = m['gyr'].copy()
        if fault:
            fault(k, m['tg'], x)
        lp, avg, ok = at_loop(m['tg'], x, ticks, fc, 1 / loop_hz)
        lps.append(lp)
        avgs.append(avg)
        oks.append(ok)
    return np.stack(lps, 1), np.stack(avgs, 1), np.all(oks, axis=0)


def orientation(imus, ticks, loop_hz, fc):
    print('orientation check')
    grav = [m['acc'].mean(axis=0) for m in imus]
    for k in range(1, len(imus)):
        c = np.dot(grav[0], grav[k]) / np.linalg.norm(grav[0]) / np.linalg.norm(grav[k])
        print('  gravity IMU1 vs IMU%d: %.2f deg apart (tilt between the chips, '
              'before accel cal)' % (k + 1, np.degrees(np.arccos(min(c, 1)))))
    _, avg, ok = run(imus, ticks, loop_hz, fc)
    avg = avg[ok]
    w = int(loop_hz)
    hp = avg - signal.lfilter(np.ones(w) / w, 1, avg, axis=0)   # remove the slow part
    hp = hp[w:]
    motion = np.sqrt(np.mean(hp[:, 0]**2, axis=0))
    if motion.max() < 0.5:
        print('  only %.2f deg/s of motion: too still to check the yaw of each chip, '
              'a wiggle recording would' % motion.max())
        return
    for k in range(1, len(imus)):
        M = np.linalg.lstsq(hp[:, 0], hp[:, k], rcond=None)[0].T
        u, _, vt = np.linalg.svd(M)
        R = u @ vt
        ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
        print('  gyro IMU%d vs IMU1: rotated %.1f deg, gains %s' % (
            k + 1, ang, np.round(np.diag(M), 3)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('log')
    ap.add_argument('--plot')
    args = ap.parse_args()

    imus, params = load(args.log)
    loop_hz = params.get('SCHED_LOOP_RATE', 400)
    fc = params.get('INS_GYRO_FILTER', 20)
    t0 = max(m['tg'][0] for m in imus) + 0.5
    t1 = min(m['tg'][-1] for m in imus)
    ticks = np.arange(t0, t1, 1 / loop_hz)
    print('%s: %d IMUs, %.0f s, %g Hz loop, gyro filter %g Hz'
          % (args.log, len(imus), t1 - t0, loop_hz, fc))
    if len(imus) != 3:
        raise SystemExit('needs three IMUs')
    orientation(imus, ticks, loop_hz, fc)

    # noise with no faults
    lp, avg, ok = run(imus, ticks, loop_hz, fc)
    lp, avg = lp[ok] - lp[ok].mean(axis=0), avg[ok] - avg[ok].mean(axis=0)
    out_lp, bad_lp, worst_lp = merge(lp, loop_hz)
    out_avg, bad_avg, worst_avg = merge(avg, loop_hz)
    n = min(len(m['acc']) for m in imus)
    acc = np.stack([m['acc'][:n] for m in imus], 1)
    acc = acc - acc.mean(axis=0)       # as if each accel were perfectly calibrated
    out_acc, bad_acc, _ = merge(acc, 25)

    print('\nnoise, still on the bench (%.0f s used)' % (ok.sum() / loop_hz))
    print('  %-7s %14s %16s %15s' % ('', 'gyro after LPF', 'angle rand walk', 'accel (25 Hz)'))
    for name in out_lp:
        print('  %-7s %9.4f deg/s %10.3f deg/rth %9.2f mg' % (
            name, out_lp[name].std(axis=0).mean(), arw(out_avg[name], loop_hz),
            out_acc[name].std(axis=0).mean() / 9.80665 * 1000))
    for label, bad, worst in (('LPF gyro', bad_lp, worst_lp), ('loop-average gyro', bad_avg, worst_avg)):
        counts = [int(np.sum(bad & (worst == k))) for k in range(3)]
        print('  voted out (%s), no faults added: IMU1 %d, IMU2 %d, IMU3 %d loops of %d'
              % (label, *counts, len(bad)))

    # faults
    rng = np.random.default_rng(1)
    tm = ticks[0] + (ticks[-1] - ticks[0]) * 0.4

    def bitflips(k, t, x):
        if k == 2:                       # IMU3: one flipped bit 8, 4 times a second
            n = int(4 * (t[-1] - t[0]))
            idx = rng.choice(len(t), n, replace=False)
            x[idx, rng.integers(0, 3, n)] += rng.choice([-1, 1], n) * 256 * LSB

    def bias(k, t, x):
        if k == 1:                       # IMU2: offset jumps by 2 deg/s (failing chip)
            x[t > tm, :] += 2.0

    def garbage(k, t, x):
        if k == 0:                       # IMU1: X stuck at full scale (dead chip)
            x[t > tm, 0] = 2000.0

    faults = [('bit flips on IMU3, 4/s', bitflips), ('IMU2 offset jumps 2 deg/s', bias),
              ('IMU1 X stuck at 2000 deg/s', garbage)]
    base_lp, base_avg, _ = run(imus, ticks, loop_hz, fc)
    base_out_lp = merge(base_lp[ok], loop_hz)[0]
    base_out_avg = merge(base_avg[ok], loop_hz)[0]
    plots = []
    for title, fn in faults:
        f_lp, f_avg, _ = run(imus, ticks, loop_hz, fc, fn)
        out_flp, bad, worst = merge(f_lp[ok], loop_hz)
        out_favg = merge(f_avg[ok], loop_hz)[0]
        print('\n%s: worst error the controller sees, and attitude error the EKF '
              'would integrate by the end' % title)
        rows = []
        for name in ('IMU1', 'IMU2', 'IMU3', 'mean', 'median', 'voted'):
            e = np.linalg.norm(out_flp[name] - base_out_lp[name], axis=1)
            ang = np.linalg.norm(np.sum(out_favg[name] - base_out_avg[name], axis=0)) / loop_hz
            print('  %-7s %10.3f deg/s %10.2f deg' % (name, e.max(), ang))
            rows.append((name, e))
        print('  voted out: IMU1 %d, IMU2 %d, IMU3 %d loops'
              % tuple(int(np.sum(bad & (worst == k))) for k in range(3)))
        plots.append((title, rows))

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        tt = ticks[ok] - ticks[ok][0]
        fig, axs = plt.subplots(len(plots), 1, figsize=(10, 8), sharex=True)
        for ax, (title, rows) in zip(axs, plots):
            for name, e in rows:
                if name in ('mean', 'median', 'voted'):
                    ax.semilogy(tt, np.maximum(e, 1e-5), label=name, lw=0.8)
            ax.set_title(title, fontsize=10)
            ax.set_ylabel('gyro error, deg/s')
            ax.set_ylim(1e-4, 3e3)
            ax.grid(True, which='major', alpha=0.3)
        axs[0].legend(loc='upper right', fontsize=8)
        axs[-1].set_xlabel('time, s')
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print('\nplot: %s' % args.plot)


if __name__ == '__main__':
    main()
