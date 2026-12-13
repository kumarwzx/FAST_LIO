#!/usr/bin/env python3
"""Compare recorded /Odometry with the simulator's ground truth."""
import sys, math
import numpy as np
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from sim_lio import truth, rot, T_STATIC

def q2R(w, x, y, z):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

d = np.load(sys.argv[1]); label = sys.argv[2]
t = d[:, 0]
p0, _, _, y0, _ = truth(t[0]); R0 = rot(y0)
tilt_err, vel_err, pos_err, w_err = [], [], [], []
for r in d:
    p, v, a, yaw, yawd = truth(r[0])
    Rt = rot(yaw); Re = q2R(*r[4:8])
    # gravity direction (world z in body frame) is frame-independent if the world z is up
    ze, zt = Re.T @ np.array([0, 0, 1]), Rt.T @ np.array([0, 0, 1])
    tilt_err.append(math.degrees(math.acos(np.clip(ze @ zt, -1, 1))))
    # estimated world frame vs truth: compare speeds and vertical components (yaw-free)
    ve = r[8:11]
    vel_err.append(abs(np.linalg.norm(ve) - np.linalg.norm(v)))
    pos_err.append(abs((r[3] - d[0, 3]) - (p[2] - p0[2])))       # height change error
    w_err.append(np.linalg.norm(r[11:14] - Rt.T @ np.array([0, 0, yawd])))
mv = t > T_STATIC
print(f'[{label}] msgs {len(d)}, t {t[0]:.1f}..{t[-1]:.1f} s')
print(f'  tilt error (est. vs true gravity dir in body) mean {np.mean(tilt_err):.3f} max {np.max(tilt_err):.3f} deg')
print(f'  height-change error  max {np.max(pos_err)*100:.1f} cm (true climb 0.60 m)')
print(f'  |v| error            mean {np.mean(np.array(vel_err)[mv])*100:.1f} max {np.max(vel_err)*100:.1f} cm/s (peak true speed {max(np.linalg.norm(truth(x)[1]) for x in t):.2f} m/s)')
print(f'  body rate error      mean {np.mean(w_err):.4f} rad/s')
print(f'  pose cov xx {d[-1,14]:.2e}  rz,rz {d[-1,15]:.2e}  twist cov vx {d[-1,16]:.2e}')
# where does the estimator think 'up' is? final vertical velocity at rest should be 0 and z moves 0.6 m
print(f'  first msg orientation q(w,x,y,z) = {np.round(d[0,4:8],4)}')
