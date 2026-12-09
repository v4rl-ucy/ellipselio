#!/usr/bin/env python3
"""Re-express a TUM trajectory of the IMU/body frame in another rigidly attached frame:
T_world_sensor = T_world_imu * T_imu_sensor. Used because the Oxford Spires ground truth is given for the
LiDAR frame (rotated ~90 deg in yaw w.r.t. the Alphasense IMU), while EllipseLIO/DLIO report the IMU pose;
SE(3) alignment absorbs this for APE but not for RPE.
usage: to_sensor_frame.py <in.tum> <out.tum> tx ty tz qx qy qz qw"""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

a = np.loadtxt(sys.argv[1], ndmin=2)
t_is = np.array([float(v) for v in sys.argv[3:6]])
R_is = R.from_quat([float(v) for v in sys.argv[6:10]])
Rw = R.from_quat(a[:, 4:8])
a[:, 1:4] = a[:, 1:4] + Rw.apply(t_is)
a[:, 4:8] = (Rw * R_is).as_quat()
np.savetxt(sys.argv[2], a, fmt='%.9f')
