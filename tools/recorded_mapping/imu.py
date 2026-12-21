"""Field-study scan/IMU alignment and orientation helpers."""

import math

import numpy as np
from scipy.spatial.transform import Rotation


LIDAR_YAW = math.radians(179.08)
LIDAR_X = 0.1185
HEADING_LAG_S = 0.017


def imu_heading(imu, gap_s=1.0, max_rate=6.0):
    """Cumulative turn about the vertical from the IMU's own orientation, as the dashboard does it (vertical_turn of
    consecutive samples); a gap or a jump starts a new epoch. Returns (stamp, heading rad, epoch)."""
    q = imu['q'] / np.linalg.norm(imu['q'], axis=1)[:, None]
    r = Rotation.from_quat(q)
    rel = r[1:] * r[:-1].inv()
    step = rel.as_rotvec()[:, 2]
    dt = np.diff(imu['stamp'])
    bad = (dt > gap_s) | (np.abs(step) > max_rate * dt + math.radians(1))
    step = np.where(bad, 0., step)
    heading = np.r_[0., np.cumsum(step)]
    epoch = np.r_[0, np.cumsum(bad)]
    return imu['stamp'], heading, epoch


def gyro_vertical_cum(imu):
    """Cumulative gyro turn about gravity (rad): R(q) w, third component (the tilt part of the fused orientation only;
    a magnetometer-driven yaw correction does not enter), trapezoid over the IMU stamps."""
    q = imu['q'] / np.linalg.norm(imu['q'], axis=1)[:, None]
    wz = Rotation.from_quat(q).apply(imu['w'])[:, 2]
    st = imu['stamp']
    dt = np.diff(st)
    inc = np.where(dt < 0.25, 0.5 * (wz[1:] + wz[:-1]) * dt, 0.)
    return st, np.r_[0., np.cumsum(inc)]
