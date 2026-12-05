#!/usr/bin/env python3
"""CPU-only synthetic replacement for FlightForge + MRS UAV System + OpenVINS (replication helper).

A procedural forest (vertical cylinder trunks on flat ground) is sampled into 3D landmarks. A kinematic
UAV follows the paths MonoSpheres sends to the MRS trajectory generator. The node publishes exactly the
inputs MonoSpheres (ov_extension.py, config flightforge.yaml) consumes:

  /uav1/open_vins/odomimu         nav_msgs/Odometry   (frame uav1/global)      -- "VIO" odometry (ground truth + small noise)
  /uav1/open_vins/points_slam     sensor_msgs/PointCloud2 (frame uav1/global)  -- landmarks visible in the camera (like OpenVINS SLAM points)
  /uav1/rgb/image_raw, camera_info  640x480 pinhole render of the visible landmarks
  TF uav1/global -> uav1/fcu (dynamic), uav1/fcu -> uav1/cam0 (static, optical frame)
  /uav1/control_manager/mpc_tracker/predicted_trajectory_debugging  geometry_msgs/PoseArray (remaining path)

and consumes
  /uav1/trajectory_generation/path  mrs_msgs/Path (frame uav1/fcu, as sent by local_navigator_module)

It also reports collisions of the UAV body (radius --uav-radius) with trunks and the ground truth
trajectory (/uav1/hw_api/ground_truth) so the monitor can integrate the distance flown.
"""
import argparse
import math
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, PoseArray, Pose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import mrs_msgs.msg
import mrs_msgs.srv


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


class World:
    def __init__(self, rng, size=90.0, n_trees=110, clear_radius=6.0):
        trees = []
        while len(trees) < n_trees:
            p = rng.uniform(-size / 2, size / 2, 2)
            if np.linalg.norm(p) < clear_radius:
                continue
            r = rng.uniform(0.3, 0.7)
            if any(np.linalg.norm(p - t[:2]) < r + t[2] + 2.5 for t in trees):
                continue
            trees.append(np.array([p[0], p[1], r]))
        self.trees = np.array(trees)
        pts = []
        for x, y, r in self.trees:
            n = 60
            a = rng.uniform(0, 2 * np.pi, n)
            z = rng.uniform(0.0, 9.0, n)
            pts.append(np.stack([x + r * np.cos(a), y + r * np.sin(a), z], 1))
        n_ground = int(size * size * 0.25)
        g = np.concatenate([rng.uniform(-size / 2, size / 2, (n_ground, 2)), np.zeros((n_ground, 1))], 1)
        pts.append(g)
        self.landmarks = np.concatenate(pts, 0)
        self.intensity = rng.integers(90, 255, len(self.landmarks))

    def occluded(self, cam, pts):
        """2D test whether the segment cam->pt crosses a trunk (other than the one the point lies on)."""
        d = pts[:, :2] - cam[:2]
        L = np.linalg.norm(d, axis=1) + 1e-9
        u = d / L[:, None]
        near = self.trees[np.linalg.norm(self.trees[:, :2] - cam[:2], axis=1) < 30.0]
        occ = np.zeros(len(pts), bool)
        for x, y, r in near:
            c = np.array([x, y]) - cam[:2]
            t = c @ u.T
            perp2 = (c @ c) - t ** 2
            hit = (perp2 < r * r) & (t > 0) & (t - np.sqrt(np.maximum(r * r - perp2, 0)) < L - 0.05)
            occ |= hit
        return occ


class SyntheticUav(Node):
    def __init__(self, a):
        super().__init__('synthetic_world')
        self.a = a
        self.rng = np.random.default_rng(a.seed)
        self.world = World(self.rng, n_trees=a.trees)
        self.pos = np.array([0.0, 0.0, a.height])
        self.yaw = 0.0
        self.vel = np.zeros(3)
        self.path = []  # list of (pos, heading or None)
        self.lock = threading.Lock()
        self.n_paths = 0
        self.collisions = 0
        self.in_collision = False
        self.min_clear = float('inf')
        self.W, self.H = 640, 480
        f = self.W / 2 / math.tan(math.radians(a.hfov) / 2)
        self.K = np.array([[f, 0, self.W / 2], [0, f, self.H / 2], [0, 0, 1]])
        # rotation cam(optical) -> fcu; columns are the camera axes in fcu: x right (= -fcu y), y down (= -fcu z), z forward (= fcu x)
        self.R_fcu_cam = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
        self.cam_offset = np.array([0.14, 0.0, 0.0])

        self.tfb = TransformBroadcaster(self)
        self.stfb = StaticTransformBroadcaster(self)
        self.pub_odom = self.create_publisher(Odometry, '/uav1/open_vins/odomimu', 50)
        self.pub_gt = self.create_publisher(Odometry, '/uav1/hw_api/ground_truth', 50)
        self.pub_odom_main = self.create_publisher(Odometry, '/uav1/estimation_manager/odom_main', 50)
        self.pub_pts = self.create_publisher(PointCloud2, '/uav1/open_vins/points_slam', 10)
        self.pub_img = self.create_publisher(Image, '/uav1/rgb/image_raw', 10)
        self.pub_info = self.create_publisher(CameraInfo, '/uav1/rgb/camera_info', 10)
        self.pub_pred = self.create_publisher(PoseArray, '/uav1/control_manager/mpc_tracker/predicted_trajectory_debugging', 10)
        self.create_subscription(mrs_msgs.msg.Path, '/uav1/trajectory_generation/path', self.cb_path, 10)
        # emulates the MRS control_manager goto_fcu service used by monospheres/scripts/goforward5m.sh
        self.create_service(mrs_msgs.srv.Vec4, '/uav1/control_manager/goto_fcu', self.cb_goto_fcu)
        self.publish_static()
        self.dt = 0.02
        self.create_timer(self.dt, self.step)
        self.create_timer(0.1, self.camera)
        self.create_timer(1.0, self.status)
        self.get_logger().info('synthetic forest: %d trunks, %d landmarks' % (len(self.world.trees), len(self.world.landmarks)))

    def publish_static(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'uav1/fcu'
        t.child_frame_id = 'uav1/cam0'
        t.transform.translation.x = float(self.cam_offset[0])
        # rotation matrix -> quaternion (fcu -> cam optical)
        R = self.R_fcu_cam  # columns = cam axes expressed in fcu
        w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
        x = (R[2, 1] - R[1, 2]) / (4 * w)
        y = (R[0, 2] - R[2, 0]) / (4 * w)
        z = (R[1, 0] - R[0, 1]) / (4 * w)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = x, y, z, w
        self.stfb.sendTransform(t)

    def cb_path(self, msg):
        with self.lock:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            new = []
            for p in msg.points:
                pl = np.array([p.position.x, p.position.y, p.position.z])
                if msg.header.frame_id.endswith('fcu'):
                    pg = self.pos + R @ pl
                    hd = self.yaw + p.heading if msg.use_heading else None
                else:
                    pg = pl
                    hd = p.heading if msg.use_heading else None
                new.append((pg, hd))
            self.path = new
            self.n_paths += 1

    def cb_goto_fcu(self, req, resp):
        g = req.goal
        with self.lock:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            self.path = [(self.pos + R @ np.array(g[:3]), self.yaw + g[3])]
        self.get_logger().info('goto_fcu %s' % list(g))
        resp.success = True
        resp.message = 'synthetic goto_fcu'
        return resp

    def step(self):
        with self.lock:
            v = np.zeros(3)
            while self.path:
                goal, hd = self.path[0]
                d = goal - self.pos
                n = np.linalg.norm(d)
                if n < 0.15:
                    self.path.pop(0)
                    continue
                v = d / n * min(self.a.speed, n / self.dt)
                if hd is not None:
                    target_yaw = hd
                elif np.linalg.norm(d[:2]) > 0.3:
                    target_yaw = math.atan2(d[1], d[0])
                else:
                    target_yaw = self.yaw
                dy = (target_yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi
                self.yaw += max(-self.a.yaw_rate * self.dt, min(self.a.yaw_rate * self.dt, dy))
                break
            self.vel = v
            self.pos = self.pos + v * self.dt
            self.pos[2] = max(self.pos[2], 0.3)
            dist = np.linalg.norm(self.world.trees[:, :2] - self.pos[:2], axis=1) - self.world.trees[:, 2]
            self.min_clear = min(self.min_clear, float(np.min(dist)))
            hit = np.min(dist) < self.a.uav_radius * 0.5 or self.pos[2] < 0.35
            if hit and not self.in_collision:
                self.collisions += 1
                self.get_logger().warn('COLLISION at %s' % np.round(self.pos, 2).tolist())
            self.in_collision = hit
            pos, yaw, vel = self.pos.copy(), self.yaw, self.vel.copy()
            remaining = [p for p, _ in self.path]
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'uav1/global'
        t.child_frame_id = 'uav1/fcu'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, pos)
        q = yaw_quat(yaw)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.tfb.sendTransform(t)
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = 'uav1/global'
        o.child_frame_id = 'uav1/fcu'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, pos)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = map(float, vel)
        self.pub_odom.publish(o)
        self.pub_gt.publish(o)
        self.pub_odom_main.publish(o)
        pa = PoseArray()
        pa.header.stamp = now
        pa.header.frame_id = 'uav1/global'
        for p in ([pos] + remaining)[:40]:
            ps = Pose()
            ps.position.x, ps.position.y, ps.position.z = map(float, p)
            ps.orientation.w = 1.0
            pa.poses.append(ps)
        self.pub_pred.publish(pa)

    def camera(self):
        with self.lock:
            pos, yaw = self.pos.copy(), self.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        R_g_fcu = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        cam = pos + R_g_fcu @ self.cam_offset
        R_g_cam = R_g_fcu @ self.R_fcu_cam
        L = self.world.landmarks
        rel = L - cam
        near = np.einsum('ij,ij->i', rel, rel) < self.a.range ** 2
        idx = np.nonzero(near)[0]
        pc = (R_g_cam.T @ rel[idx].T).T
        front = pc[:, 2] > 0.3
        idx, pc = idx[front], pc[front]
        uv = (self.K @ pc.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        inimg = (uv[:, 0] >= 0) & (uv[:, 0] < self.W) & (uv[:, 1] >= 0) & (uv[:, 1] < self.H)
        idx, pc, uv = idx[inimg], pc[inimg], uv[inimg]
        if len(idx):
            vis = ~self.world.occluded(cam, L[idx])
            idx, pc, uv = idx[vis], pc[vis], uv[vis]
        stamp = self.get_clock().now().to_msg()
        # SLAM points (like OpenVINS: at most ~150 tracked features, small noise)
        sel = idx
        if len(sel) > self.a.max_pts:
            sel = self.rng.choice(sel, self.a.max_pts, replace=False)
        pts = L[sel] + self.rng.normal(0, self.a.noise, (len(sel), 3))
        h = Header(stamp=stamp, frame_id='uav1/global')
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
        pcl = PointCloud2(header=h, height=1, width=len(pts), fields=fields, is_bigendian=False, point_step=12,
                          row_step=12 * len(pts), is_dense=True, data=pts.astype(np.float32).tobytes())
        self.pub_pts.publish(pcl)
        # image: dark sky / grey ground, landmarks as blobs
        img = np.full((self.H, self.W), 40, np.uint8)
        img[self.H // 2:, :] = 70
        order = np.argsort(-pc[:, 2]) if len(pc) else []
        for k in order:
            u, v = int(uv[k, 0]), int(uv[k, 1])
            r = max(1, int(6.0 / pc[k, 2]))
            img[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1] = self.world.intensity[idx[k]]
        rgb = np.repeat(img[:, :, None], 3, 2)
        im = Image(header=Header(stamp=stamp, frame_id='uav1/cam0'), height=self.H, width=self.W, encoding='bgr8',
                   is_bigendian=0, step=3 * self.W, data=rgb.tobytes())
        self.pub_img.publish(im)
        ci = CameraInfo(header=im.header, height=self.H, width=self.W, distortion_model='plumb_bob')
        ci.k = self.K.flatten().tolist()
        ci.d = [0.0] * 5
        ci.r = np.eye(3).flatten().tolist()
        P = np.zeros((3, 4)); P[:3, :3] = self.K
        ci.p = P.flatten().tolist()
        self.pub_info.publish(ci)
        self.last_visible = len(idx)

    def status(self):
        with self.lock:
            self.get_logger().info('[synth] pos=%s yaw=%.2f paths_received=%d waypoints_left=%d visible_landmarks=%d collisions=%d'
                                   % (np.round(self.pos, 2).tolist(), self.yaw, self.n_paths, len(self.path),
                                      getattr(self, 'last_visible', 0), self.collisions))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--trees', type=int, default=110)
    ap.add_argument('--height', type=float, default=3.0)
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--yaw-rate', type=float, default=0.6)
    ap.add_argument('--hfov', type=float, default=90.0)
    ap.add_argument('--range', type=float, default=20.0)
    ap.add_argument('--max-pts', type=int, default=150)
    ap.add_argument('--noise', type=float, default=0.03)
    ap.add_argument('--uav-radius', type=float, default=0.8)
    a = ap.parse_args()
    rclpy.init()
    n = SyntheticUav(a)
    import signal
    stop = {'v': False}
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('v', True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('v', True))
    while rclpy.ok() and not stop['v']:
        rclpy.spin_once(n, timeout_sec=0.05)
    print('[synth] FINAL collisions=%d min_clearance_to_trunk_surface_m=%.2f paths_received=%d final_pos=%s'
          % (n.collisions, n.min_clear, n.n_paths, np.round(n.pos, 2).tolist()), flush=True)


if __name__ == '__main__':
    main()
