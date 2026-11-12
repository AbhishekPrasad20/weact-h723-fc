"""Find exactly how IMU2 and IMU3 sit relative to IMU1, including the twist
about the vertical that a still board can't show, from a recording where the
board was turned every which way:
    python calibrate.py data/run.bin [out.json]

All three gyros feel the same rotation, each in its own slightly turned
frame, so over thousands of samples their rate vectors pin down:
- the rotation between them (Kabsch/Wahba: the best rotation fitting one
  set of vectors onto the other), used for both gyro and accel
- the full 3x3 gyro map, rotation times scale and cross-axis terms, which
  also takes out the ~1% scale differences between the gyros
Writes imu_cal.json (or out.json) for compare.py --cal.
"""
import json
import os
import sys

import numpy as np

import compare as C
import filters as F

MOVING = 1.0        # rad/s: only use samples where the board really turns


def fit(src, dst):
    """Best rotation R and best linear map A with dst ~ R src and dst ~ A src"""
    H = src.T @ dst
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    A = (dst.T @ src) @ np.linalg.inv(src.T @ src)
    return R, A


def describe(R, A, src, dst):
    roll, pitch, yaw = np.degrees(F.dcm_to_euler(R))
    # split A into a rotation and a symmetric stretch: A = Ra S
    U, s, Vt = np.linalg.svd(A)
    S = Vt.T @ np.diag(s) @ Vt
    res_r = np.sqrt(np.mean(np.sum((dst - src @ R.T)**2, axis=1)))
    res_a = np.sqrt(np.mean(np.sum((dst - src @ A.T)**2, axis=1)))
    return ('turned roll %+.2f, pitch %+.2f, yaw (twist) %+.2f deg from IMU1\n'
            '    gyro scale vs IMU1 %s %%, largest cross-axis %.2f %%\n'
            '    fit error left: %.1f mrad/s with the rotation, %.1f with the full map' % (
                roll, pitch, yaw, np.round((np.diag(S) - 1) * 100, 2),
                100 * np.abs(S - np.diag(np.diag(S))).max(), 1000 * res_r, 1000 * res_a))


def main():
    path = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'imu_cal.json')
    t, gyros, accels, ekf, meta = C.load(path)
    fast = np.abs(gyros[0]).max(axis=1) > MOVING
    print('%s: %d samples turning faster than %.0f deg/s' % (
        os.path.basename(path), fast.sum(), np.degrees(MOVING)))
    cal = {'from': os.path.basename(path)}
    for n in (1, 2):
        src, dst = gyros[n][fast], gyros[0][fast]
        R, A = fit(src, dst)
        print('  IMU%d %s' % (n + 1, describe(R, A, src, dst)))
        cal['IMU%d' % (n + 1)] = {'rotation': R.tolist(), 'gyro': A.tolist()}
    with open(out, 'w') as f:
        json.dump(cal, f, indent=1)
    print('saved to %s' % out)


if __name__ == '__main__':
    main()
