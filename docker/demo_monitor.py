#!/usr/bin/env python3
"""Demo monitor for the MonoSpheres exploration run (replication helper, not upstream).

Subscribes to:
  /spheremap_freespace   (MarkerArray, SPHERE markers = MonoSpheres free-space spheres)
  /spheres               (MarkerArray, POINTS markers: red = obstacle surfels, blue = frontiers)
  odometry topics given on the command line (distance flown is integrated for each)
Every 10 s it prints a status line and appends a CSV row (t, explored free-space volume, ...).
At the end (SIGINT/SIGTERM or --duration) it prints a final summary as `[monitor] FINAL ...`.

Explored volume = volume of the union of all free-space spheres, voxelized at --voxel m.
"""
import argparse
import math
import signal
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


def union_volume(centers, radii, voxel):
    if len(centers) == 0:
        return 0.0
    occ = set()
    for c, r in zip(centers, radii):
        lo = np.floor((c - r) / voxel).astype(int)
        hi = np.floor((c + r) / voxel).astype(int)
        xs = np.arange(lo[0], hi[0] + 1)
        ys = np.arange(lo[1], hi[1] + 1)
        zs = np.arange(lo[2], hi[2] + 1)
        g = np.stack(np.meshgrid(xs, ys, zs, indexing='ij'), -1).reshape(-1, 3)
        p = (g + 0.5) * voxel
        inside = np.sum((p - c) ** 2, axis=1) <= r * r
        for k in map(tuple, g[inside]):
            occ.add(k)
    return len(occ) * voxel ** 3


class Monitor(Node):
    def __init__(self, args):
        super().__init__('demo_monitor')
        self.args = args
        self.t0 = time.time()
        self.n_spheres = 0
        self.centers = np.zeros((0, 3))
        self.radii = np.zeros(0)
        self.n_surfels = 0
        self.n_frontiers = 0
        self.n_sphere_msgs = 0
        self.n_outline_msgs = 0
        self.max_volume = 0.0
        self.volume = 0.0
        self.dist = {t: 0.0 for t in args.odom}
        self.last = {t: None for t in args.odom}
        self.npos = {t: 0 for t in args.odom}
        self.first = {t: None for t in args.odom}
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(MarkerArray, '/spheremap_freespace', self.cb_spheres, qos)
        self.create_subscription(MarkerArray, '/spheres', self.cb_outline, qos)
        oq = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        for t in args.odom:
            self.create_subscription(Odometry, t, lambda m, t=t: self.cb_odom(t, m), oq)
        self.csv = open(args.csv, 'w')
        self.csv.write('t_wall,explored_volume_m3,n_spheres,n_obstacle_pts,n_frontiers,' +
                       ','.join('dist_' + t.strip('/').replace('/', '_') for t in args.odom) + '\n')
        self.create_timer(10.0, self.report)

    def cb_spheres(self, msg):
        c, r = [], []
        for m in msg.markers:
            if m.type == Marker.SPHERE and m.action == Marker.ADD:
                c.append([m.pose.position.x, m.pose.position.y, m.pose.position.z])
                r.append(m.scale.x / 2.0)
        self.n_sphere_msgs += 1
        self.n_spheres = len(c)
        self.centers = np.array(c).reshape(-1, 3)
        self.radii = np.array(r)

    def cb_outline(self, msg):
        self.n_outline_msgs += 1
        for m in msg.markers:
            if m.type != Marker.POINTS:
                continue
            if m.color.r > 0.9 and m.color.b < 0.1:
                self.n_surfels = len(m.points)
            elif m.color.b > 0.9 and m.color.r < 0.9:
                self.n_frontiers = len(m.points)

    def cb_odom(self, topic, msg):
        p = msg.pose.pose.position
        cur = np.array([p.x, p.y, p.z])
        if not np.all(np.isfinite(cur)):
            return
        if self.first[topic] is None:
            self.first[topic] = cur
        if self.last[topic] is not None:
            d = np.linalg.norm(cur - self.last[topic])
            if d < 5.0:  # ignore jumps (estimator switches / resets)
                self.dist[topic] += d
        self.last[topic] = cur
        self.npos[topic] += 1

    def report(self):
        self.volume = union_volume(self.centers, self.radii, self.args.voxel)
        self.max_volume = max(self.max_volume, self.volume)
        t = time.time() - self.t0
        dists = ','.join('%.2f' % self.dist[k] for k in self.args.odom)
        self.csv.write('%.1f,%.1f,%d,%d,%d,%s\n' % (t, self.volume, self.n_spheres, self.n_surfels, self.n_frontiers, dists))
        self.csv.flush()
        ds = ' '.join('%s=%.1fm' % (k, self.dist[k]) for k in self.args.odom)
        self.get_logger().info('[monitor] t=%.0fs spheres=%d explored_volume=%.0f m3 obstacle_pts=%d frontiers=%d | dist %s'
                               % (t, self.n_spheres, self.volume, self.n_surfels, self.n_frontiers, ds))

    def final(self):
        self.report()
        print('[monitor] FINAL spheremap_msgs=%d spheres=%d explored_volume_m3=%.1f max_explored_volume_m3=%.1f '
              'obstacle_pts=%d frontiers=%d' % (self.n_sphere_msgs, self.n_spheres, self.volume, self.max_volume,
                                                self.n_surfels, self.n_frontiers), flush=True)
        for k in self.args.odom:
            disp = 0.0
            if self.first[k] is not None and self.last[k] is not None:
                disp = float(np.linalg.norm(self.last[k] - self.first[k]))
            print('[monitor] FINAL odom %s msgs=%d distance_flown_m=%.2f net_displacement_m=%.2f last_pos=%s'
                  % (k, self.npos[k], self.dist[k], disp,
                     None if self.last[k] is None else np.round(self.last[k], 2).tolist()), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--odom', nargs='+', default=['/uav1/estimation_manager/odom_main'])
    ap.add_argument('--csv', default='/tmp/exploration_progress.csv')
    ap.add_argument('--voxel', type=float, default=0.5)
    ap.add_argument('--duration', type=float, default=0)
    args = ap.parse_args()
    rclpy.init()
    node = Monitor(args)
    stop = {'v': False}

    def handler(*_):
        stop['v'] = True
    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)
    t0 = time.time()
    while rclpy.ok() and not stop['v']:
        rclpy.spin_once(node, timeout_sec=0.2)
        if args.duration > 0 and time.time() - t0 > args.duration:
            break
    node.final()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
