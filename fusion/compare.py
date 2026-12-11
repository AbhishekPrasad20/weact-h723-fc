"""Run the three filters on a recording from record.py, or a .bin log from
the SD card, and compare them with ArduPilot's EKF. Needs numpy and
matplotlib, so use Windows python:
    python compare.py data/run.csv
    python compare.py data/run.bin [--skip SECONDS]

Prints how noisy each IMU is alone and averaged while the board sits still,
then each filter's error against the EKF, run on each IMU and on the average
of all three, and saves a plot to out/<recording name>.png.

The EKF here runs on IMU1 only, at the full 400 Hz loop rate, so it is the
reference. To make the IMUs comparable, IMU2 and IMU3 are first tilted onto
IMU1 using the still part at the start of the recording.
"""
import json
import os
import sys

import numpy as np

import filters as F

# rad/s on any IMU1 gyro axis that means the board is moving. Well above the
# gyro noise, but low enough to catch a slow start
MOTION = 0.05
# what ArduPilot sets the BMI160s to: +-2000 deg/s and +-16 g
GYRO_RANGE = np.radians(2000)
ACCEL_RANGE = 16 * F.GRAVITY


def load(path):
    """Time (s), gyros (rad/s) and accels (m/s^2) of the three IMUs, the
    EKF roll, pitch and yaw at the same times, and the level trim"""
    if path.lower().endswith('.bin'):
        return load_log(path)
    return load_csv(path)


def load_log(path):
    """A .bin log with every raw gyro sample (INS_RAW_LOG_OPT bit 1, or the
    IMU_RAW log bit), taken before ArduPilot's filters. Accel comes from the
    raw ACC messages if logged (IMU_RAW), otherwise from ArduPilot's
    filtered IMU messages. The EKF attitude comes from ANG, logged every
    loop with ATTITUDE_FAST, or else the 10 Hz ATT. Each IMU has its own
    clock, so everything is interpolated onto IMU1's gyro sample times"""
    import dflog
    log = dflog.read(path, ['GYR', 'ACC', 'IMU', 'ANG', 'ATT', 'PARM', 'DSF'])
    p = dflog.params(log)

    def series(msg, n, cols):
        m = log[msg]
        keep = m['I'] == n
        stamp = m['SampleUS'] if 'SampleUS' in m else m['TimeUS']
        t, first = np.unique(stamp[keep], return_index=True)
        return t, np.column_stack([m[c][keep][first] for c in cols])

    accel_msg = 'ACC' if 'ACC' in log else 'IMU'
    grid, _ = series('GYR', 0, ['GyrX'])
    imus = len(np.unique(log['GYR']['I']))
    gyros, accels = [], []
    for n in range(imus):
        for msg, cols, out in (('GYR', ('GyrX', 'GyrY', 'GyrZ'), gyros),
                               (accel_msg, ('AccX', 'AccY', 'AccZ'), accels)):
            ts, v = series(msg, n, cols)
            print('  IMU%d %s %s: %.0f samples/s, longest gap %.1f ms' % (
                n + 1, 'gyro' if msg == 'GYR' else 'accel', msg,
                (len(ts) - 1) / (ts[-1] - ts[0]) * 1e6, np.diff(ts).max() / 1000))
            out.append(np.column_stack([np.interp(grid, ts, v[:, k]) for k in range(3)]))
    if 'DSF' in log:
        print('  log messages dropped by the board: %d' % log['DSF']['Dp'][-1])
    # past its range a sensor just reads its limit and the rest is lost
    for n in range(imus):
        g = np.abs(gyros[n]).max(axis=1)
        a = np.abs(accels[n]).max(axis=1)
        print('  IMU%d peak %4.0f deg/s, %4.1f g; at the limit for %d gyro and %d accel samples' % (
            n + 1, np.degrees(g.max()), a.max() / F.GRAVITY,
            np.sum(g > 0.97 * GYRO_RANGE), np.sum(a > 0.97 * ACCEL_RANGE)))

    att = log['ANG' if 'ANG' in log else 'ATT']
    gaps = np.diff(att['TimeUS'])
    print('  EKF attitude %s: %.0f per second, longest gap %.1f ms' % (
        'ANG' if 'ANG' in log else 'ATT', 1e6 / np.median(gaps), gaps.max() / 1000))
    ekf = [np.interp(grid, att['TimeUS'], np.unwrap(np.radians(att[k])))
           for k in ('Roll', 'Pitch', 'Yaw')]
    meta = {'trim_x': p.get('AHRS_TRIM_X', 0.0), 'trim_y': p.get('AHRS_TRIM_Y', 0.0),
            'raw_accel': accel_msg == 'ACC',
            # device type of each gyro, from its ID (bits 16-23)
            'devtypes': [int(p.get(name, 0)) >> 16 & 0xFF
                         for name in ('INS_GYR_ID', 'INS_GYR2_ID', 'INS_GYR3_ID')][:imus]}
    bridge_holes(grid, gyros, ekf, meta)
    return (grid - grid[0]) / 1e6, gyros, accels, ekf, meta


def bridge_holes(grid, gyros, ekf, meta):
    """When the SD card falls behind, the board drops whole stretches of log
    messages. The EKF itself missed nothing, so across each hole feed the
    filters the rotation the EKF saw (body frame, trim taken off). That is
    only the change in attitude, so any error a filter had going into the
    hole is kept"""
    dt = np.diff(grid) / 1e6
    # samples come in bursts each time the driver reads the IMU's FIFO, so
    # the gap between bursts is not a hole. Lost log stretches are 100 ms+
    holes = np.flatnonzero(dt > max(3 * np.median(dt), 0.02)) + 1
    if not len(holes):
        return
    untrim = F.euler_to_dcm(meta['trim_x'], meta['trim_y'], 0)
    for i in holes:
        Ra = F.euler_to_dcm(*(e[i - 1] for e in ekf)) @ untrim
        Rb = F.euler_to_dcm(*(e[i] for e in ekf)) @ untrim
        q = F.dcm_to_quat(Ra.T @ Rb)
        s = np.linalg.norm(q[1:])
        axis = q[1:] / s if s > 1e-9 else np.array([1.0, 0, 0])
        angle = 2 * np.arctan2(s, q[0])
        # past half a turn the same end attitude has more than one answer:
        # take the one closest to how fast the gyro was turning either side
        guess = (gyros[0][i - 1] + gyros[0][i]) / 2 * dt[i - 1]
        turn = min((axis * (angle + 2 * np.pi * k) for k in (-1, 0, 1)),
                   key=lambda v: np.linalg.norm(v - guess))
        for g in gyros:
            g[i] = turn / dt[i - 1]
    print('  %d holes in the log, %.2f s in all, bridged with the EKF\'s rotation' % (
        len(holes), dt[holes - 1].sum()))


def load_csv(path):
    """A recording from record.py"""
    with open(path) as f:
        lines = f.read().splitlines()
    meta = {}
    for line in lines:
        parts = line[1:].split()
        if line.startswith('#') and len(parts) == 2:
            meta[parts[0]] = float(parts[1])
    rows = [line for line in lines if line and not line.startswith('#')]
    names = rows[0].split(',')
    data = np.loadtxt(rows[1:], delimiter=',', ndmin=2)
    col = {n: data[:, i] for i, n in enumerate(names)}

    t = (col['t_us'] - col['t_us'][0]) / 1e6
    gyros = [np.column_stack([col['g%d%s' % (n, ax)] for ax in 'xyz']) / 1000 for n in (1, 2, 3)]
    accels = [np.column_stack([col['a%d%s' % (n, ax)] for ax in 'xyz']) * F.GRAVITY / 1000
              for n in (1, 2, 3)]

    # one ATTITUDE per row, repeated if none came in between
    ms, first = np.unique(col['att_ms'], return_index=True)
    t_att = (ms - col['t_us'][0] / 1000) / 1000
    ekf = [np.interp(t, t_att, np.unwrap(col[k][first])) for k in ('roll', 'pitch', 'yaw')]
    return t, gyros, accels, ekf, meta


def down(roll, pitch):
    """NED down seen from the body: the bottom row of the rotation matrix"""
    return np.column_stack([-np.sin(pitch), np.sin(roll) * np.cos(pitch),
                            np.cos(roll) * np.cos(pitch)])


def tilt_error(a, b):
    """Angle in degrees between two sets of down vectors"""
    return np.degrees(np.arccos(np.clip(np.sum(a * b, axis=1), -1, 1)))


def run(cls, t, gyro, accel, yaw0, trim):
    """Return the filter's roll, pitch, yaw over time, in the same trimmed
    frame as ArduPilot's ATTITUDE, and the filter itself"""
    roll0, pitch0 = F.tilt_from_accel(accel[:10].mean(axis=0))
    f = cls(roll0, pitch0, yaw0)
    rpy = np.empty((len(t), 3))
    rpy[0] = F.dcm_to_euler(f.dcm() @ trim)
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt > 0:
            f.update(gyro[i], accel[i], dt)
        rpy[i] = F.dcm_to_euler(f.dcm() @ trim)
    return rpy, f


def noise_report(gyros, accels):
    """Split what each IMU sees while 'still' into its own noise and real
    shaking of the board. Real shaking is the same in all three, so it
    cancels in the difference between two IMUs, whose variance is the sum of
    their own noise variances. Three pairs give three equations for three
    unknowns (the "three-cornered hat" used for comparing clocks)."""
    print('\nwhile still (standard deviation, mean of the 3 axes):')
    print('              gyro mrad/s            accel mG')
    print('  source      total  own noise       total  own noise')
    own = {}
    for kind, data in (('gyro', gyros), ('accel', accels)):
        v12, v13, v23 = (np.var(data[i] - data[j], axis=0) for i, j in ((0, 1), (0, 2), (1, 2)))
        var = [np.clip(x, 0, None) for x in ((v12 + v13 - v23) / 2, (v12 + v23 - v13) / 2,
                                             (v13 + v23 - v12) / 2)]
        own[kind] = [np.sqrt(x) for x in var] + [np.sqrt(sum(var)) / 3]
    for n in range(4):
        g = gyros[n] if n < 3 else sum(gyros) / 3
        a = accels[n] if n < 3 else sum(accels) / 3
        print('  %-8s  %7.3f  %7.3f       %7.3f  %7.3f' % (
            'IMU%d' % (n + 1) if n < 3 else 'average', g.std(axis=0).mean(), own['gyro'][n].mean(),
            a.std(axis=0).mean(), own['accel'][n].mean()))
    for kind in ('gyro', 'accel'):
        single = np.mean([own[kind][n].mean() for n in range(3)])
        print('  averaging made the %s\'s own noise %.2fx smaller (%.2f if all three were '
              'equally noisy)' % (kind, single / own[kind][3].mean(), np.sqrt(3)))
    shake = np.sqrt(np.clip(gyros[0].var(axis=0) - own['gyro'][0]**2, 0, None))
    print('  real shaking of the board, per gyro axis: %s mrad/s' % np.round(shake, 2))


def stats(err):
    if len(err) == 0:
        return '        -        '
    return '%5.2f %5.2f %5.2f' % (np.sqrt(np.mean(err**2)), np.percentile(err, 95), err.max())


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('path')
    ap.add_argument('--skip', type=float, default=0,
                    help='seconds to leave out at the start, e.g. an early knock')
    ap.add_argument('--cal', help='imu_cal.json from calibrate.py: line IMU2 and IMU3 up '
                    'fully (twist and gyro scale too) instead of tilt only')
    args = ap.parse_args()
    path = args.path
    t, gyros, accels, ekf, meta = load(path)
    if args.skip:
        cut = np.searchsorted(t, args.skip)
        t = t[cut:] - t[cut]
        gyros, accels = [g[cut:] for g in gyros], [a[cut:] for a in accels]
        ekf = [e[cut:] for e in ekf]
    rate = (len(t) - 1) / (t[-1] - t[0])
    print('%s: %.1f s at %.0f Hz' % (os.path.basename(path), t[-1], rate))

    moving = np.flatnonzero(np.abs(gyros[0]).max(axis=1) > MOTION)
    start = moving[0] if len(moving) else len(t)
    if start > 10 * rate:
        # a log can start long before the board was picked up: keep 10 s
        cut = start - int(10 * rate)
        t, start = t[cut:] - t[cut], start - cut
        gyros, accels = [g[cut:] for g in gyros], [a[cut:] for a in accels]
        ekf = [e[cut:] for e in ekf]
    still = slice(0, max(0, start - int(0.5 * rate)))
    if still.stop < rate:
        print('less than 1 s of the board sitting still at the start, so the '
              'IMUs are not lined up and noise is not measured')
        rotations = [np.eye(3)] * 3
    else:
        rotations = F.alignment([a[still].mean(axis=0) for a in accels])
        print('\nstill for the first %.1f s. IMU tilt relative to IMU1: %s' % (
            t[still.stop - 1], ', '.join('IMU%d %.2f deg' % (n + 1, np.degrees(np.arccos(
                np.clip((np.trace(R) - 1) / 2, -1, 1)))) for n, R in enumerate(rotations) if n)))

    gyro_maps = rotations
    if args.cal:
        with open(args.cal) as f:
            cal = json.load(f)
        gyro_maps = [np.eye(3)] + [np.array(cal[k]['gyro']) for k in ('IMU2', 'IMU3')]
        # the gyros' rotation brings the twist. The accel inside each chip
        # sits a few tenths of a degree off its gyro, so when there is a
        # still part, nudge it until gravity lines up exactly
        rotations = [np.eye(3)] + [np.array(cal[k]['rotation']) for k in ('IMU2', 'IMU3')]
        if still.stop >= rate:
            g1 = accels[0][still].mean(axis=0)
            rotations = [F.rotation_between(R @ a[still].mean(axis=0), g1) @ R
                         for R, a in zip(rotations, accels)]
        print('IMU2 and IMU3 lined up fully with %s (made from %s)' % (args.cal, cal['from']))

    gyros = [g @ M.T for g, M in zip(gyros, gyro_maps)]
    accels = [a @ R.T for a, R in zip(accels, rotations)]
    sources = {'IMU%d' % (n + 1): (gyros[n], accels[n]) for n in range(3)}
    sources['average'] = (sum(gyros) / 3, sum(accels) / 3)

    if still.stop >= rate:
        noise_report([g[still] * 1000 for g in gyros], [a[still] * 1000 / F.GRAVITY for a in accels])

    if start < len(t):
        speed = np.degrees(np.abs(gyros[0][start:]).max())
        moved = np.sum(np.abs(gyros[0][start:]).max(axis=1) > 2 * MOTION) / rate
        span = ['%s %.0f to %.0f' % (n, np.degrees(np.min(e[start:])), np.degrees(np.max(e[start:])))
                for n, e in (('roll', ekf[0]), ('pitch', ekf[1]))]
        print('\nmoving for %.1f s, up to %.0f deg/s, %s deg' % (moved, speed, ', '.join(span)))
        if moved < 10:
            print('  that is too little motion to say much about the filters')

    trim = F.euler_to_dcm(meta.get('trim_x', 0), meta.get('trim_y', 0), 0).T
    ekf_down = down(ekf[0], ekf[1])
    results = {}
    print('\ntilt error against the EKF in degrees (rms / 95% / max), and yaw '
          'drift at the end:')
    print('  source   filter          still              moving             yaw')
    for name, (g, a) in sources.items():
        for fname, cls in F.FILTERS.items():
            rpy, f = run(cls, t, g, a, ekf[2][0], trim)
            err = tilt_error(down(rpy[:, 0], rpy[:, 1]), ekf_down)
            yaw = np.degrees(F.wrap_pi(rpy[-1, 2] - ekf[2][-1]))
            results[name, fname] = rpy, err, f
            print('  %-8s %-14s %s  %s  %+6.1f' % (name, fname, stats(err[still]),
                                                    stats(err[start:]), yaw))

    for fname in ('mahony', 'kalman'):
        b = results['average', fname][2].gyro_bias
        print('%s gyro bias estimate on the average: %s mrad/s' % (fname, np.round(1000 * b, 2)))

    if start < len(t):
        # the filters see ArduPilot's 20 Hz filtered IMU data, the EKF the
        # raw samples, so find how far behind the filters are
        rpy = results['average', 'kalman'][0]
        lags = np.arange(0, 0.061, 0.0025)
        rms = []
        for lag in lags:
            shifted = down(np.interp(t - lag, t, ekf[0]), np.interp(t - lag, t, ekf[1]))
            e = tilt_error(down(rpy[:, 0], rpy[:, 1]), shifted)[start:]
            rms.append(np.sqrt(np.mean(e**2)))
        best = int(np.argmin(rms))
        print('kalman on the average lags the EKF by about %.1f ms; moving rms error %.2f deg '
              'with that taken out' % (1000 * lags[best], rms[best]))

    plot(path, t, ekf, results, start)


def plot(path, t, ekf, results, start):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    for k, label in ((0, 'roll'), (1, 'pitch')):
        ax[k].plot(t, np.degrees(F.wrap_pi(ekf[k])), color='black', lw=2.5, label='ArduPilot EKF')
        for fname in F.FILTERS:
            ax[k].plot(t, np.degrees(results['average', fname][0][:, k]), lw=1, label=fname)
        ax[k].set_ylabel('%s (deg)' % label)
    for fname in F.FILTERS:
        ax[2].plot(t, results['average', fname][1], lw=1, label=fname)
    ax[2].set_ylabel('tilt error vs EKF (deg)')
    ax[2].set_xlabel('time (s)')
    if start < len(t):
        for a in ax:
            a.axvline(t[start], color='grey', ls=':', lw=1)
    ax[0].legend(loc='upper right', ncol=4)
    ax[0].set_title('%s: filters on the average of all three IMUs' % os.path.basename(path))
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
    os.makedirs(out, exist_ok=True)
    png = os.path.join(out, os.path.splitext(os.path.basename(path))[0] + '.png')
    fig.savefig(png, dpi=110)
    print('plot saved to %s' % png)


if __name__ == '__main__':
    main()
