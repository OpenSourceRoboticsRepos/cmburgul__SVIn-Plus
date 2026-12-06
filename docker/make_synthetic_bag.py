#!/usr/bin/env python3
"""Generate a synthetic underwater SVIn+ dataset as a ROS 2 bag (sqlite3).

A down-looking stereo camera on a vehicle flies a figure-eight 3 m above a textured
seafloor (plane z=0, world z up). Topics (same names as svin_aqua2_A6_uw.launch.py
after remapping):
  /cam0/image_raw, /cam1/image_raw   sensor_msgs/Image mono8 640x480, 20 Hz
  /imu                               sensor_msgs/Imu 200 Hz (specific force, body rates)
  /depth                             nav_msgs/Odometry, pose.position.z = depth below surface [m], 20 Hz
  /dvl_vel                           nav_msgs/Odometry, twist.linear = velocity in DVL frame, 10 Hz
Ground truth (IMU frame S in world) is written to <out>/groundtruth.csv.
Optionally, a 'turbid water' segment with nearly textureless images is inserted.
"""
import argparse, os, shutil
import numpy as np
import cv2
from scipy.spatial.transform import Rotation as Rot

import rclpy.serialization as ser
import rosbag2_py
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time

T0 = 1700000000.0
SURFACE_Z = 8.0          # water surface height in world frame -> depth = SURFACE_Z - z
FX, W, H = 400.0, 640, 480
BASELINE = 0.12
TEX_RES = 0.01           # m per texture pixel
TEX_X, TEX_Y = (-12.0, 12.0), (-10.0, 10.0)

# camera 0 in IMU frame S: looking down (cam z = -S z), cam x = -S y, cam y = -S x
R_SC = np.column_stack([[0, -1, 0], [-1, 0, 0], [0, 0, -1]]).astype(float)
P_SC0 = np.array([0.05, 0.0, -0.05])
P_SC1 = P_SC0 + R_SC @ np.array([BASELINE, 0, 0])
# DVL frame V in S: mounted 0.2 m behind, same orientation
R_SV = np.eye(3)
P_SV = np.array([-0.2, 0.0, -0.1])


def tau(t):  # smooth start from rest
    Tr = 3.0
    return t - Tr * (1 - np.exp(-t / Tr))


def pose(t):
    s = tau(t)
    p = np.array([4.0 * np.sin(0.25 * s), 2.0 * np.sin(0.5 * s), 3.0 + 0.3 * np.sin(0.4 * s)]) - np.array([0, 0, 0])
    eul = [0.10 * np.sin(0.7 * s), 0.08 * np.sin(0.5 * s), 0.6 * np.sin(0.2 * s)]
    return p, Rot.from_euler('xyz', eul).as_matrix()


def kinematics(t, h=1e-4):
    p, R = pose(t)
    pp, Rp = pose(t + h)
    pm, Rm = pose(t - h)
    v = (pp - pm) / (2 * h)
    a = (pp - 2 * p + pm) / (h * h)
    w = Rot.from_matrix(Rm.T @ Rp).as_rotvec() / (2 * h)   # body rates
    return p, R, v, a, w


def make_texture(rng):
    w = int((TEX_X[1] - TEX_X[0]) / TEX_RES)
    h = int((TEX_Y[1] - TEX_Y[0]) / TEX_RES)
    tex = np.zeros((h, w), np.float32)
    for scale, amp in [(4, 40), (16, 50), (64, 60)]:
        small = rng.random((h // scale + 2, w // scale + 2)).astype(np.float32)
        tex += amp * cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC)[:h, :w]
    tex = cv2.normalize(tex, None, 30, 200, cv2.NORM_MINMAX).astype(np.uint8)
    for _ in range(9000):  # rocks / shells: blobs and boxes with sharp corners
        x, y = int(rng.integers(0, w)), int(rng.integers(0, h))
        c = int(rng.integers(0, 256))
        r = int(rng.integers(4, 25))
        if rng.random() < 0.5:
            cv2.circle(tex, (x, y), r, c, -1)
        else:
            cv2.rectangle(tex, (x, y), (x + r, y + int(rng.integers(4, 25))), c, -1)
    return tex


def render(tex, R_WS, p_WS, P_SC):
    R_WC = R_WS @ R_SC
    p_WC = p_WS + R_WS @ P_SC
    R_CW = R_WC.T
    t_CW = -R_CW @ p_WC
    K = np.array([[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1]])
    A = np.array([[TEX_RES, 0, TEX_X[0]], [0, TEX_RES, TEX_Y[0]], [0, 0, 1]])  # tex px -> world XY
    Hm = K @ np.column_stack([R_CW[:, 0], R_CW[:, 1], t_CW]) @ A
    return cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)


def stamp(t):
    ts = T0 + t
    sec = int(ts)
    return Time(sec=sec, nanosec=int(round((ts - sec) * 1e9)) % 1000000000)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=40.0)
    ap.add_argument('--turbid', default='', help='start:end [s] of a low-visibility segment')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    if os.path.exists(args.out):
        shutil.rmtree(args.out)
    os.makedirs(args.out)
    bag_dir = os.path.join(args.out, 'bag')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for tid, (name, typ) in enumerate([('/cam0/image_raw', 'sensor_msgs/msg/Image'), ('/cam1/image_raw', 'sensor_msgs/msg/Image'),
                      ('/imu', 'sensor_msgs/msg/Imu'), ('/depth', 'nav_msgs/msg/Odometry'),
                      ('/dvl_vel', 'nav_msgs/msg/Odometry')]):
        writer.create_topic(rosbag2_py.TopicMetadata(tid, name, typ, 'cdr'))  # Jazzy signature

    tex = make_texture(rng)
    turb = tuple(float(x) for x in args.turbid.split(':')) if args.turbid else None
    g = np.array([0, 0, 9.81])
    events = []
    n_imu = int(args.duration * 200)
    for i in range(n_imu + 1):
        events.append((i / 200.0, 0, 'imu'))
    for i in range(int(args.duration * 20) + 1):
        events.append((i / 20.0, 1, 'cam'))
    events.sort()
    gt = open(os.path.join(args.out, 'groundtruth.csv'), 'w')
    gt.write('#t px py pz qx qy qz qw\n')
    ncam = 0
    for t, _, kind in events:
        p, R, v, a, w = kinematics(t)
        ns = int(round((T0 + t) * 1e9))
        if kind == 'imu':
            m = Imu()
            m.header.stamp = stamp(t); m.header.frame_id = 'imu'
            f = R.T @ (a + g) + rng.normal(0, 0.01, 3)
            om = w + rng.normal(0, 0.0005, 3)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = f
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = om
            m.orientation_covariance[0] = -1
            writer.write('/imu', ser.serialize_message(m), ns)
            continue
        q = Rot.from_matrix(R).as_quat()
        gt.write('%.9f %.6f %.6f %.6f %.8f %.8f %.8f %.8f\n' % (T0 + t, *p, *q))
        for ci, P in enumerate([P_SC0, P_SC1]):
            img = render(tex, R, p, P)
            if turb and turb[0] <= t < turb[1]:   # turbid water: haze + heavy blur
                img = (0.15 * cv2.GaussianBlur(img, (0, 0), 6) + 0.85 * 120).astype(np.uint8)
            img = np.clip(img.astype(np.float32) + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)
            m = Image()
            m.header.stamp = stamp(t); m.header.frame_id = 'cam%d' % ci
            m.height, m.width, m.encoding, m.step = H, W, 'mono8', W
            m.data = img.tobytes()
            writer.write('/cam%d/image_raw' % ci, ser.serialize_message(m), ns)
        d = Odometry()
        d.header.stamp = stamp(t); d.header.frame_id = 'depth'
        d.pose.pose.position.z = float(SURFACE_Z - p[2] + rng.normal(0, 0.005))
        writer.write('/depth', ser.serialize_message(d), ns)
        if ncam % 2 == 0:
            vV = R_SV.T @ (R.T @ v + np.cross(w, P_SV)) + rng.normal(0, 0.01, 3)
            o = Odometry()
            o.header.stamp = stamp(t); o.header.frame_id = 'dvl'
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = vV
            o.twist.covariance[0] = o.twist.covariance[7] = o.twist.covariance[14] = 1e-4
            writer.write('/dvl_vel', ser.serialize_message(o), ns)
        ncam += 1
    gt.close()
    del writer
    print('[gen] wrote %d stereo frames, %d IMU samples, duration %.1f s, turbid=%s -> %s'
          % (ncam, n_imu + 1, args.duration, args.turbid or 'none', args.out))


if __name__ == '__main__':
    main()
