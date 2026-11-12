"""Check the filters against a made-up motion where the true attitude is
known: swinging roll, pitch and yaw, a gyro bias and sensor noise. The calm
case has nothing else; the moving case adds up to 0.15 g of sideways and
forwards acceleration, which looks like up to 9 degrees of tilt to the
accelerometer. Run with any python that has numpy:  python simtest.py"""
import numpy as np
from filters import FILTERS, GRAVITY, euler_to_dcm, dcm_to_euler, wrap_pi

RATE = 100.0
SECS = 60.0
rng = np.random.default_rng(1)


def truth(t):
    roll = np.radians(40) * np.sin(0.9 * t)
    pitch = np.radians(30) * np.sin(0.6 * t + 0.5)
    yaw = np.radians(90) * np.sin(0.2 * t)
    return euler_to_dcm(roll, pitch, yaw)


def body_rate(t, h=1e-5):
    # R^T dR/dt is skew(omega) for a body-frame rate omega
    R = truth(t)
    W = R.T @ (truth(t + h) - truth(t - h)) / (2 * h)
    return np.array([W[2, 1], W[0, 2], W[1, 0]])


t = np.arange(0, SECS, 1 / RATE)
Rs = [truth(x) for x in t]
# what is left after ArduPilot zeroes the gyros at boot (0 to 0.4 mrad/s
# measured on the board)
bias = np.array([0.0003, -0.0004, 0.0002])
gyro = np.array([body_rate(x) for x in t]) + bias + rng.normal(0, 0.003, (len(t), 3))
lin_ned = np.column_stack([1.5 * np.sin(1.3 * t), 1.0 * np.sin(0.8 * t + 1), 0 * t])
cases = {}
for case, lin in (('calm', 0 * lin_ned), ('moving', lin_ned)):
    accel = np.array([R.T @ (a - [0, 0, GRAVITY]) for R, a in zip(Rs, lin)])
    cases[case] = accel + rng.normal(0, 0.02, accel.shape)

print('true gyro bias %s rad/s' % bias)
for case, accel in cases.items():
    for name, cls in FILTERS.items():
        # start 3 degrees off in roll and pitch to see it converge
        r0, p0, y0 = dcm_to_euler(Rs[0])
        f = cls(r0 + 0.05, p0 - 0.05, y0)
        tilt = []
        for i in range(1, len(t)):
            f.update(gyro[i], accel[i], t[i] - t[i - 1])
            tilt.append(np.dot(f.dcm()[2], Rs[i][2]))
        # angle between true and estimated down, after 10 s of settling
        tilt = np.degrees(np.arccos(np.clip(tilt[int(10 * RATE):], -1, 1)))
        yaw_err = np.degrees(wrap_pi(dcm_to_euler(f.dcm())[2] - dcm_to_euler(Rs[-1])[2]))
        extra = ''
        if hasattr(f, 'gyro_bias'):
            extra = '  bias found %s' % np.round(f.gyro_bias, 4)
        print('%-6s %-13s tilt error rms %.2f max %.2f deg, yaw off %+5.1f deg%s' % (
            case, name, np.sqrt(np.mean(tilt**2)), tilt.max(), yaw_err, extra))
