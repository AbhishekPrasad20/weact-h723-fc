"""Three attitude filters: complementary, Mahony and an error-state Kalman
filter, plus helpers for combining the board's three IMUs.

Everything uses ArduPilot's axes: body X forward, Y right, Z down (FRD), and
the attitude is the rotation from the body to NED (north, east, down). An
accelerometer measures the push that holds it up, so at rest it reads 1 g
pointing *up*: a level board reads (0, 0, -9.81) m/s^2.

Each filter is built from an initial roll, pitch and yaw in radians and has
update(gyro, accel, dt) with gyro in rad/s, accel in m/s^2 and dt in seconds,
and dcm() returning the current body to NED rotation matrix.
"""
import numpy as np

GRAVITY = 9.80665


def skew(v):
    """Matrix form of the cross product: skew(a) @ b == cross(a, b)"""
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def wrap_pi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def quat_mul(a, b):
    """Hamilton product, quaternions stored as (w, x, y, z)"""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])


def quat_from_rotvec(v):
    """Quaternion for a rotation of |v| radians about the axis v"""
    angle = np.linalg.norm(v)
    if angle < 1e-12:
        return np.array([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    s = np.sin(angle / 2) / angle
    return np.array([np.cos(angle / 2), s * v[0], s * v[1], s * v[2]])


def quat_from_euler(roll, pitch, yaw):
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([cr*cp*cy + sr*sp*sy,
                     sr*cp*cy - cr*sp*sy,
                     cr*sp*cy + sr*cp*sy,
                     cr*cp*sy - sr*sp*cy])


def quat_to_dcm(q):
    w, x, y, z = q
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
                     [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
                     [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]])


def dcm_to_quat(R):
    """Quaternion of a rotation matrix, with w >= 0"""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def euler_to_dcm(roll, pitch, yaw):
    """Same as ArduPilot's Matrix3::from_euler (yaw, then pitch, then roll)"""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([[cp*cy, sr*sp*cy - cr*sy, cr*sp*cy + sr*sy],
                     [cp*sy, sr*sp*sy + cr*cy, cr*sp*sy - sr*cy],
                     [-sp, sr*cp, cr*cp]])


def dcm_to_euler(R):
    """Same as ArduPilot's Matrix3::to_euler"""
    return (np.arctan2(R[2, 1], R[2, 2]),
            -np.arcsin(np.clip(R[2, 0], -1.0, 1.0)),
            np.arctan2(R[1, 0], R[0, 0]))


def tilt_from_accel(accel):
    """Roll and pitch that would make a still board read this accel"""
    ax, ay, az = accel
    return np.arctan2(-ay, -az), np.arctan2(ax, np.hypot(ay, az))


def rotation_between(a, b):
    """Smallest rotation matrix that turns direction a into direction b"""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    s, c = np.linalg.norm(v), np.dot(a, b)
    if s < 1e-12:
        return np.eye(3)
    vx = skew(v)
    return np.eye(3) + vx + vx @ vx * ((1 - c) / s**2)


class Complementary:
    """Integrates the gyro as Euler angle rates, then nudges roll and pitch
    toward the accelerometer's answer with time constant tau seconds. Short
    tau trusts the accel (noisy, fooled by acceleration), long tau trusts the
    gyro (smooth, but drifts). The Euler rates divide by cos(pitch), so this
    one breaks down when the nose points straight up or down."""

    def __init__(self, roll, pitch, yaw, tau=2.0):
        self.rpy = np.array([roll, pitch, yaw], dtype=float)
        self.tau = tau

    def update(self, gyro, accel, dt):
        r, p, y = self.rpy
        gx, gy, gz = gyro
        cp = np.cos(p)
        if abs(cp) < 1e-3:
            cp = np.copysign(1e-3, cp)
        side = gy * np.sin(r) + gz * np.cos(r)
        r += dt * (gx + np.sin(p) / cp * side)
        p += dt * (gy * np.cos(r) - gz * np.sin(r))
        y += dt * side / cp
        # past straight up or down, the same attitude is pitch 180 - p with
        # roll and yaw half a turn round. Keep pitch within +-90 like the
        # accel's answer, or the two pull against each other
        if abs(p) > np.pi / 2:
            p = np.copysign(np.pi, p) - p
            r += np.pi
            y += np.pi

        acc_roll, acc_pitch = tilt_from_accel(accel)
        k = dt / (self.tau + dt)
        r += k * wrap_pi(acc_roll - r)
        p += k * (acc_pitch - p)
        self.rpy = np.array([wrap_pi(r), p, wrap_pi(y)])

    def dcm(self):
        return euler_to_dcm(*self.rpy)


class Mahony:
    """Quaternion attitude with a PI controller on the gravity error. The
    error is the cross product between where the accel says "down" is and
    where the current attitude says it is; kp feeds it back as an extra
    rotation rate (time constant about 1/kp seconds) and ki integrates it,
    which ends up cancelling any gyro bias."""

    def __init__(self, roll, pitch, yaw, kp=0.5, ki=0.02):
        self.q = quat_from_euler(roll, pitch, yaw)
        self.kp, self.ki = kp, ki
        self.integral = np.zeros(3)

    def update(self, gyro, accel, dt):
        w = np.asarray(gyro, dtype=float)
        n = np.linalg.norm(accel)
        if n > 1e-3:
            down_measured = -np.asarray(accel) / n
            # the NED down axis seen from the body is the bottom row of R
            down_estimated = quat_to_dcm(self.q)[2]
            error = np.cross(down_measured, down_estimated)
            self.integral += self.ki * error * dt
            w = w + self.kp * error + self.integral
        self.q = quat_mul(self.q, quat_from_rotvec(w * dt))
        self.q /= np.linalg.norm(self.q)

    @property
    def gyro_bias(self):
        return -self.integral

    def dcm(self):
        return quat_to_dcm(self.q)


class Kalman:
    """Error-state (multiplicative) extended Kalman filter, the same family
    as ArduPilot's EKF but with only attitude and gyro bias.

    The quaternion and bias are the best guess. The filter also tracks a 6x6
    covariance P of how wrong that guess might be: three small rotation
    angles about the body axes, then three bias errors. Each gyro sample
    moves the guess forward and grows P; each accel sample is compared with
    the gravity direction the guess predicts, and the Kalman gain decides how
    much of the difference to believe. The accel is trusted less the further
    its magnitude is from 1 g, since then the board is clearly accelerating.

    gyro_noise   rad/s/sqrt(Hz), how fast attitude uncertainty grows
    bias_walk    rad/s^2/sqrt(Hz), how fast the gyro bias can wander
    accel_noise  how far off the gravity direction from one accel sample at
                 100 Hz may be (unit vector; other rates are scaled to give
                 the same weight per second). Far above the sensor's real noise, since
                 when held or flying most of the error is the board's own
                 acceleration, which the magnitude check below can't see
    accel_trust  extra accel error per g of magnitude away from 1 g

    init_bias is small because ArduPilot zeroes the gyros at every boot; a
    loose one lets the filter blame fast-motion errors on a bias that isn't
    there. For a gyro nobody has zeroed, raise it to about 0.01.
    """

    def __init__(self, roll, pitch, yaw, gyro_noise=0.002, bias_walk=1e-6,
                 accel_noise=0.3, accel_trust=2.0,
                 init_angle=np.radians(5), init_bias=0.0005):
        self.q = quat_from_euler(roll, pitch, yaw)
        self.bias = np.zeros(3)
        self.P = np.diag([init_angle**2] * 3 + [init_bias**2] * 3)
        self.gyro_noise, self.bias_walk = gyro_noise, bias_walk
        self.accel_noise, self.accel_trust = accel_noise, accel_trust

    def update(self, gyro, accel, dt):
        # predict: rotate by the bias-corrected rate, then grow P
        w = np.asarray(gyro, dtype=float) - self.bias
        step = quat_from_rotvec(w * dt)
        self.q = quat_mul(self.q, step)
        self.q /= np.linalg.norm(self.q)

        # the angle errors are about body axes, so they turn with the body.
        # Use the exact rotation: the usual I - skew(w) dt is 5 degrees per
        # step off at 500 deg/s, which smears the ever-growing yaw
        # uncertainty into roll and pitch until accel corrections twist yaw
        F = np.eye(6)
        F[:3, :3] = quat_to_dcm(step).T
        F[:3, 3:] = -np.eye(3) * dt
        Q = np.diag([self.gyro_noise**2 * dt] * 3 + [self.bias_walk**2 * dt] * 3)
        self.P = F @ self.P @ F.T + Q

        # correct: measured "up" direction against the predicted one
        n = np.linalg.norm(accel)
        if n < 1e-3:
            return
        z = np.asarray(accel) / n
        h = -quat_to_dcm(self.q)[2]
        H = np.zeros((3, 6))
        H[:, :3] = skew(h)
        sigma = self.accel_noise + self.accel_trust * abs(n / GRAVITY - 1)
        # scaled so each second of accel data carries the same weight
        # whatever the sample rate
        R = np.eye(3) * sigma**2 * (0.01 / dt)

        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ (z - h)
        # Joseph form keeps P symmetric and positive
        I_KH = np.eye(6) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        # gravity can't tell which way the board faces, so drop any turn
        # about the vertical; without a compass yaw is the gyro's alone
        dx[:3] -= np.dot(dx[:3], h) * h
        self.q = quat_mul(self.q, quat_from_rotvec(dx[:3]))
        self.q /= np.linalg.norm(self.q)
        self.bias += dx[3:]

    @property
    def gyro_bias(self):
        return self.bias

    def dcm(self):
        return quat_to_dcm(self.q)


FILTERS = {'complementary': Complementary, 'mahony': Mahony, 'kalman': Kalman}


def alignment(rest_accels):
    """Given each IMU's mean accel while the board sat still, return the
    rotation that tilts each IMU onto IMU1. Only tilt can be found this way;
    a twist about the gravity direction is invisible to a still board."""
    return [rotation_between(a, rest_accels[0]) for a in rest_accels]


def combine(gyros, accels, rotations):
    """Average the IMUs after rotating each onto IMU1. With independent
    noise, the average of three is sqrt(3) = 1.73 times quieter."""
    g = sum(gyro @ R.T for gyro, R in zip(gyros, rotations)) / len(gyros)
    a = sum(accel @ R.T for accel, R in zip(accels, rotations)) / len(accels)
    return g, a
