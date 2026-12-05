#!/usr/bin/env python3
"""Wait until the UAV height (odom_main z) exceeds --height (replication helper)."""
import argparse
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry

ap = argparse.ArgumentParser()
ap.add_argument('--topic', default='/uav1/estimation_manager/odom_main')
ap.add_argument('--height', type=float, default=2.5)
ap.add_argument('--timeout', type=float, default=120)
a = ap.parse_args()
rclpy.init()
n = rclpy.create_node('wait_takeoff')
st = {'z': None}
n.create_subscription(Odometry, a.topic, lambda m: st.__setitem__('z', m.pose.pose.position.z), qos_profile_sensor_data)
t0 = time.time()
last = 0
while time.time() - t0 < a.timeout:
    rclpy.spin_once(n, timeout_sec=0.2)
    if st['z'] is not None and st['z'] > a.height:
        print('[demo] takeoff done, z=%.2f' % st['z'])
        sys.exit(0)
    if time.time() - last > 10:
        last = time.time()
        print('[demo] waiting for takeoff, z=%s' % st['z'], flush=True)
print('[demo] takeoff timeout, z=%s' % st['z'])
sys.exit(1)
