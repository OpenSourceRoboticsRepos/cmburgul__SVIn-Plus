#!/usr/bin/env python3
"""Record /okvis_odometry while the synthetic bag plays, then compute the absolute
trajectory error (ATE) against groundtruth.csv after an SE(3) alignment (no scale).

usage: record_and_eval.py <groundtruth.csv> <out_prefix> <stop_file>
Recording stops when <stop_file> exists (created by run_demo.sh after the bag has played).
"""
import os, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry


class Rec(Node):
    def __init__(self):
        super().__init__('svin_eval_recorder')
        self.data = {}
        self.create_subscription(Odometry, '/okvis_odometry', self.cb, QoSProfile(depth=1000))

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        self.data[round(t, 4)] = (p.x, p.y, p.z)


def umeyama_se3(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    C = (dst - md).T @ (src - ms)
    U, _, Vt = np.linalg.svd(C)
    S = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    return R, md - R @ ms


def main():
    gt_file, prefix, stop_file = sys.argv[1:4]
    rclpy.init()
    n = Rec()
    while not os.path.exists(stop_file):
        rclpy.spin_once(n, timeout_sec=0.1)
    t_end = time.time() + 3.0
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    est = n.data
    n.destroy_node()
    rclpy.shutdown()

    gt = np.loadtxt(gt_file)
    gt_t = np.round(gt[:, 0], 4)
    pairs = [(gt[i, 1:4], est[t]) for i, t in enumerate(gt_t) if t in est]
    with open(prefix + '_traj.csv', 'w') as f:
        f.write('#t px py pz\n')
        for t in sorted(est):
            f.write('%.4f %.6f %.6f %.6f\n' % (t, *est[t]))
    if len(pairs) < 10:
        print('[eval] %s: only %d estimated poses matched ground truth (%d received)' % (prefix, len(pairs), len(est)))
        print('[eval] %s ATE_RMSE=nan matched=%d/%d' % (os.path.basename(prefix), len(pairs), len(gt)))
        return
    G = np.array([p[0] for p in pairs]); E = np.array([p[1] for p in pairs])
    R, t = umeyama_se3(E, G)
    Ea = (R @ E.T).T + t
    err = np.linalg.norm(Ea - G, axis=1)
    ate = float(np.sqrt(np.mean(err ** 2)))
    length = float(np.sum(np.linalg.norm(np.diff(G, axis=0), axis=1)))
    zerr = float(np.sqrt(np.mean((Ea[:, 2] - G[:, 2]) ** 2)))
    print('[eval] %s ATE_RMSE=%.3f m max=%.3f m final=%.3f m z_RMSE=%.3f m path=%.1f m (%.2f%% of path) matched=%d/%d'
          % (os.path.basename(prefix), ate, err.max(), err[-1], zerr, length, 100 * ate / length, len(pairs), len(gt)))


if __name__ == '__main__':
    main()
