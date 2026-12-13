#!/usr/bin/env python3
"""Synthetic Mid-360 + 200 Hz FC-IMU for FAST-LIO2 (uav-fc-imu branch) end-to-end checks.

The vehicle starts static on a tilted surface (roll 8 deg, pitch 5 deg), then translates
and yaws inside a room with a few boxes. Publishes /livox/lidar (CustomMsg, ray-cast with
per-point time offsets) and /fc_imu (sensor_msgs/Imu, specific force incl. gravity, noise),
both stamped on a fake 2020 'lidar clock'. Records /Odometry and compares with ground truth.
"""
import sys, time, math, json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import PointCloud2, PointField

G = 9.81
T0 = 1.6e9                      # fake lidar-clock epoch (2020)
import os
ROLL0, PITCH0 = math.radians(float(os.environ.get('ROLL0','8'))), math.radians(float(os.environ.get('PITCH0','5')))
Z0 = float(os.environ.get('Z0','1.23')); YAW0 = math.radians(float(os.environ.get('YAW0','17'))); AB = float(os.environ.get('AB','1'))
T_STATIC, T_END = 4.0, 14.0
rng = np.random.default_rng(1)

def Rx(a): c, s = math.cos(a), math.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a): c, s = math.cos(a), math.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a): c, s = math.cos(a), math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def smooth(t, t0, T):           # 0..1 minimum-jerk, with 1st/2nd derivative
    u = np.clip((t - t0) / T, 0.0, 1.0)
    s = 10*u**3 - 15*u**4 + 6*u**5
    ds = (30*u**2 - 60*u**3 + 30*u**4) / T
    dds = (60*u - 180*u**2 + 120*u**3) / T**2
    inside = (t > t0) & (t < t0 + T)
    return s, ds * inside, dds * inside

def truth(t):
    """world (gravity-aligned, z up) pose, velocity, acceleration, yaw rate"""
    t = np.asarray(t, float)
    sx, dsx, ddsx = smooth(t, T_STATIC, 8.0)
    sy, dsy, ddsy = smooth(t, T_STATIC + 1.0, 6.0)
    sz, dsz, ddsz = smooth(t, T_STATIC + 2.0, 4.0)
    sw, dsw, ddsw = smooth(t, T_STATIC + 0.5, 7.0)
    p = np.stack([-2.0 + 4.0*sx, -1.0 + 2.0*sy, Z0 + 0.6*sz], -1)
    v = np.stack([4.0*dsx, 2.0*dsy, 0.6*dsz], -1)
    a = np.stack([4.0*ddsx, 2.0*ddsy, 0.6*ddsz], -1)
    yaw = YAW0 + math.radians(40.0) * sw
    yawd = math.radians(40.0) * dsw
    return p, v, a, yaw, yawd

def rot(yaw):
    return Rz(yaw) @ Ry(PITCH0) @ Rx(ROLL0)

# ---- scene: room [-6,6]x[-5,5]x[0,4] + boxes -------------------------------------------------
ROOM_LO, ROOM_HI = np.array([-6., -5., 0.]), np.array([6., 5., 4.])
BOXES = [((-4.5, 2.0, 0.0), (-3.0, 4.0, 2.0)), ((2.0, -4.5, 0.0), (4.0, -3.0, 1.5)),
         ((3.5, 2.5, 0.0), (5.0, 3.5, 3.0)), ((-1.0, -4.8, 0.0), (0.2, -4.0, 2.5)),
         ((-5.5, -3.0, 2.8), (-4.0, -1.0, 4.0))]

def raycast(o, d):
    """o: (3,) origin, d: (N,3) unit dirs (world). returns range (N,)"""
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / d
        t1 = (ROOM_LO - o) * inv; t2 = (ROOM_HI - o) * inv
        r = np.min(np.maximum(t1, t2), axis=1)                    # exit of the room
        for lo, hi in BOXES:
            lo, hi = np.array(lo), np.array(hi)
            a1 = (lo - o) * inv; a2 = (hi - o) * inv
            tn = np.max(np.minimum(a1, a2), axis=1); tf = np.min(np.maximum(a1, a2), axis=1)
            hit = (tn <= tf) & (tn > 0.05)
            r = np.where(hit & (tn < r), tn, r)
    return r

# Mid-360-like pattern: azimuth 360 deg, elevation -7..52 deg, 10 Hz scan, N points
N_PTS = 12000
def scan_dirs(k):
    az = rng.uniform(0, 2*np.pi, N_PTS)
    el = np.radians(rng.uniform(-7.0, 52.0, N_PTS))
    return np.stack([np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)], -1)

def stamp(t):
    s = T0 + t
    return Time(sec=int(s), nanosec=int(round((s - int(s)) * 1e9)))

class Sim(Node):
    def __init__(self, out):
        super().__init__('lio_sim')
        self.pub_imu = self.create_publisher(Imu, '/fc_imu', QoSProfile(depth=2000))
        # LIDAR_FMT=pc2 (default): PointCloud2 as published by kumarwzx/livox_ros_driver2 (lidar_type 5)
        # LIDAR_FMT=custom: livox CustomMsg (lidar_type 1)
        self.pc2 = os.environ.get('LIDAR_FMT', 'pc2') == 'pc2'
        self.pub_lid = self.create_publisher(PointCloud2 if self.pc2 else CustomMsg, '/livox/lidar', 20)
        self.odom = []
        self.create_subscription(Odometry, '/Odometry', self.cb, 200)
        self.out = out
        self.gb = np.array([0.003, -0.002, 0.001]); self.ab = AB*np.array([0.05, -0.04, 0.03])

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9 - T0
        p = m.pose.pose.position; q = m.pose.pose.orientation
        tw = m.twist.twist; c = m.pose.covariance
        self.odom.append([t, p.x, p.y, p.z, q.w, q.x, q.y, q.z, tw.linear.x, tw.linear.y, tw.linear.z,
                          tw.angular.x, tw.angular.y, tw.angular.z, c[0], c[21], m.twist.covariance[0]])

    def imu_msg(self, t):
        p, v, a, yaw, yawd = truth(t)
        R = rot(yaw)
        f = R.T @ (a + np.array([0, 0, G])) + self.ab + rng.normal(0, 0.03, 3)
        w = R.T @ np.array([0, 0, yawd]) + self.gb + rng.normal(0, 0.002, 3)
        m = Imu(); m.header.stamp = stamp(t); m.header.frame_id = 'fc_imu'
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, f)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, w)
        m.orientation.w = 1.0
        return m

    def scan_msg(self, k):
        t0 = 0.1 * k
        dirs = scan_dirs(k)
        toff = np.sort(rng.uniform(0, 0.0999, N_PTS))
        pts = []
        p, _, _, yaw, _ = truth(t0 + toff)
        msg = CustomMsg(); msg.header.stamp = stamp(t0); msg.header.frame_id = 'livox_frame'
        msg.timebase = int((T0 + t0) * 1e9); msg.lidar_id = 0
        for i in range(N_PTS):          # sensor pose at each point's own time (motion distortion)
            pass
        # vectorised: group by 1 ms slots for the pose
        slots = np.floor(toff * 1000).astype(int)
        rng_all = np.empty(N_PTS)
        for s in np.unique(slots):
            idx = np.where(slots == s)[0]
            ts = t0 + s * 1e-3 + 5e-4
            ps, _, _, ys, _ = truth(ts)
            Rw = rot(ys)
            rng_all[idx] = raycast(ps, dirs[idx] @ Rw.T)
            toff[idx] = s * 1e-3 + 5e-4
        rng_all += rng.normal(0, 0.01, N_PTS)
        xyz = dirs * rng_all[:, None]
        if self.pc2:   # packed 22-byte points: x y z intensity (f4), tag line (u1), offset_time (u4, ns)
            dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'tag', 'line', 'offset_time'],
                           'formats': ['<f4', '<f4', '<f4', '<f4', 'u1', 'u1', '<u4'],
                           'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 22})
            a = np.zeros(N_PTS, dt)
            a['x'], a['y'], a['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
            a['intensity'] = 100.0; a['tag'] = 0x10; a['line'] = np.arange(N_PTS) % 4
            a['offset_time'] = np.round(toff * 1e9).astype(np.uint32)
            pc = PointCloud2(); pc.header = msg.header; pc.height = 1; pc.width = N_PTS
            F = PointField
            pc.fields = [F(name='x', offset=0, datatype=F.FLOAT32, count=1), F(name='y', offset=4, datatype=F.FLOAT32, count=1),
                         F(name='z', offset=8, datatype=F.FLOAT32, count=1), F(name='intensity', offset=12, datatype=F.FLOAT32, count=1),
                         F(name='tag', offset=16, datatype=F.UINT8, count=1), F(name='line', offset=17, datatype=F.UINT8, count=1),
                         F(name='offset_time', offset=18, datatype=F.UINT32, count=1)]
            pc.point_step = 22; pc.row_step = 22 * N_PTS; pc.is_dense = True; pc.is_bigendian = False
            pc.data = a.tobytes()
            return pc
        for i in range(N_PTS):
            cp = CustomPoint()
            cp.offset_time = int(toff[i] * 1e9)
            cp.x, cp.y, cp.z = float(xyz[i, 0]), float(xyz[i, 1]), float(xyz[i, 2])
            cp.reflectivity = 100; cp.tag = 0x10; cp.line = i % 4
            pts.append(cp)
        msg.points = pts; msg.point_num = N_PTS
        return msg

    def run(self):
        dt_imu = 0.005
        n_imu = int(T_END / dt_imu)
        wall0 = time.time()
        k_scan = 0
        next_scan = None
        for i in range(n_imu + 1):
            t = i * dt_imu
            # the scan covering [0.1k, 0.1k+0.1) is published after its end (like the driver)
            if t >= 0.1 * (k_scan + 1) + 0.002:
                self.pub_lid.publish(self.scan_msg(k_scan)); k_scan += 1
            self.pub_imu.publish(self.imu_msg(t))
            while time.time() - wall0 < t:
                rclpy.spin_once(self, timeout_sec=0.001)
        end = time.time() + 3.0
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        np.save(self.out, np.array(self.odom))
        print(f'recorded {len(self.odom)} odometry messages, {k_scan} scans')

if __name__ == '__main__':
    rclpy.init()
    s = Sim(sys.argv[1]); s.run(); rclpy.shutdown()
