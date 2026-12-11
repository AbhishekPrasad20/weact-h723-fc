"""Check the merged IMU (the firmware's virtual IMU4) in a log against the
three real IMUs it is made from. Needs every IMU logged each loop:

    python3 sdrecord.py /dev/ttyS8 data/h743_merged.bin --secs 60 --bitmask 262273 --raw-opt 0
    python mergecheck.py data/h743_merged.bin

Per IMU: gyro and accel noise, angle random walk and how often it was
healthy. For the merged one: whether each loop it is the weighted mean of
the real IMUs (weights from the MRG messages the firmware logs at 10 Hz,
the ones just before or just after the loop; logs from before the
weighting have none and use equal weights), or the weighted mean of all
but one (that one voted out), and which.
"""
import argparse

import numpy as np

import dflog


def arw(rate, fs):
    """angle random walk, deg/rt(h), from the Allan deviation at 1 s"""
    theta = np.concatenate([np.zeros((1, 3)), np.cumsum(rate, axis=0) / fs])
    m = int(round(fs))
    d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
    return np.sqrt(np.mean(d**2, axis=0) / 2).mean() * 60


def weighted(real, w, skip=None):
    """per loop and axis weighted mean of real (loops x imus x 3), leaving out imu skip"""
    if skip is not None:
        real, w = np.delete(real, skip, axis=1), np.delete(w, skip, axis=1)
    return (real * w).sum(axis=1) / w.sum(axis=1)


def which_out(merged, real, w, ok):
    """per loop: -1 if merged is the weighted mean of all real IMUs, k if it
    is that of all but IMU k, -2 if neither, -3 if some real IMU was
    unhealthy. Also the residual of the best fit, in units of the tolerance"""
    n = real.shape[1]
    cands = [weighted(real, w)] + [weighted(real, w, k) for k in range(n)]
    # the logged weights are up to 100 ms old and drift a little meanwhile,
    # so allow 2% of the IMUs' spread, plus float rounding
    spread = real.max(axis=1) - real.min(axis=1)
    tol = 0.02 * spread + 1e-5 * np.maximum(np.abs(real).max(axis=1), 1.0)
    res = np.stack([(np.abs(merged - c) / tol).max(axis=1) for c in cands], 1)
    best = res.argmin(axis=1)
    out = np.where(best == 0, -1, best - 1)
    fit = res[np.arange(len(res)), best]
    out[fit > 1] = -2
    out[~ok] = -3
    return out, fit


def weights_at(mrg, times, real, prefix, after=False):
    """MRG weights (loops x imus x 3) around each loop: the last ones logged
    before it, or with after the first ones logged after it. Loops past
    either end of the messages take the nearest; with no MRG, equal weights"""
    w = np.full((len(times), len(real), 3), 1.0 / len(real))
    if mrg is None:
        return w
    for k, i in enumerate(real):
        s = mrg['I'] == i
        t = mrg['TimeUS'][s]
        if not len(t):
            continue
        wi = np.column_stack([mrg[prefix + c][s] for c in 'XYZ'])
        if after:
            j = np.searchsorted(t, times, side='left')
        else:
            j = np.searchsorted(t, times, side='right') - 1
        w[:, k] = wi[np.clip(j, 0, len(t) - 1)]
    return w


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('log')
    args = ap.parse_args()

    log = dflog.read(args.log, ['IMU', 'MRG'])
    imu, mrg = log['IMU'], log.get('MRG')
    inst = np.unique(imu['I'])
    if len(inst) < 4:
        raise SystemExit('only IMUs %s in the log: is the merged IMU in the firmware, '
                         'and INS_ENABLE_MASK bit 3 set?' % (inst + 1))
    # each loop logs every instance with the same TimeUS: keep loops that have all
    per = {i: {t: k for k, t in enumerate(imu['TimeUS'][imu['I'] == i])} for i in inst}
    times = sorted(set.intersection(*(set(p) for p in per.values())))
    rows = {i: np.flatnonzero(imu['I'] == i)[[per[i][t] for t in times]] for i in inst}
    times = np.array(times)
    t = times / 1e6
    fs = 1 / np.median(np.diff(t))
    g = {i: np.column_stack([imu[c][rows[i]] for c in ('GyrX', 'GyrY', 'GyrZ')]) for i in inst}
    a = {i: np.column_stack([imu[c][rows[i]] for c in ('AccX', 'AccY', 'AccZ')]) for i in inst}
    gh = {i: imu['GH'][rows[i]].astype(bool) for i in inst}
    ah = {i: imu['AH'][rows[i]].astype(bool) for i in inst}
    print('%s: %d loops at %.0f Hz (%.0f s)' % (args.log, len(t), fs, t[-1] - t[0]))
    if fs < 100:
        print('  IMU is only logged at %.0f Hz: record with --bitmask 262273 for every loop' % fs)

    print('\n        gyro noise   angle rand walk   accel noise   healthy')
    for i in inst:
        name = 'IMU%d%s' % (i + 1, ' (merged)' if i == inst[-1] else '')
        gd = np.degrees(g[i] - g[i].mean(axis=0))
        ad = (a[i] - a[i].mean(axis=0)) / 9.80665 * 1000
        print('  %-14s %7.4f deg/s %8.3f deg/rth %8.2f mg   %5.1f%%' % (
            name, gd.std(axis=0).mean(), arw(gd, fs), ad.std(axis=0).mean(),
            100 * np.mean(gh[i] & ah[i])))

    real, m = inst[:-1], inst[-1]
    if mrg is None:
        print('\nno MRG messages (firmware before the weighting): taking equal weights')
    else:
        print('\nweights in the merged IMU (mean over the log), and the noise the firmware measured:')
        print('        gyro X/Y/Z          accel X/Y/Z        gyro noise   accel noise')
        for i in real:
            s = mrg['I'] == i
            gw = [mrg['GW' + c][s].mean() for c in 'XYZ']
            aw = [mrg['AW' + c][s].mean() for c in 'XYZ']
            gn = mrg['GN'][s][mrg['GN'][s] > 0]
            an = mrg['AN'][s][mrg['AN'][s] > 0]
            print('  IMU%d  %.2f %.2f %.2f      %.2f %.2f %.2f      %.4f deg/s  %.2f mg' % (
                i + 1, *gw, *aw, np.median(gn) if len(gn) else 0,
                (np.median(an) if len(an) else 0) / 9.80665 * 1000))

    for label, data, health, prefix, count in (('gyro', g, gh, 'GW', 'GO'), ('accel', a, ah, 'AW', 'AO')):
        ok = np.all([health[i] for i in real], axis=0)
        x = np.stack([data[i] for i in real], 1)
        # the weights move a little between messages (fast after a glitch):
        # take whichever of the messages either side fits the loop better
        out, fit = which_out(data[m], x, weights_at(mrg, times, real, prefix), ok)
        out2, fit2 = which_out(data[m], x, weights_at(mrg, times, real, prefix, after=True), ok)
        better = fit2 < fit
        out[better], fit[better] = out2[better], fit2[better]
        print('\n%s, %d loops with all real IMUs healthy:' % (label, ok.sum()))
        print('  merged = weighted mean of all  %d' % np.sum(out == -1))
        for k in range(len(real)):
            logged = ''
            if mrg is not None:
                logged = '   (firmware counted %d)' % mrg[count][mrg['I'] == real[k]].sum()
            print('  IMU%d voted out                %d%s' % (real[k] + 1, np.sum(out == k), logged))
        print('  matches neither (a bug)        %d' % np.sum(out == -2))
        print('  loops with an unhealthy IMU    %d' % np.sum(out == -3))
        print('  worst fit %.2f of the tolerance (median %.3f)' % (fit[ok].max(), np.median(fit[ok])))


if __name__ == '__main__':
    main()
