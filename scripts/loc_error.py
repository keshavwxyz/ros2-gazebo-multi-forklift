#!/usr/bin/env python3
"""
Record the localization error of each forklift against the simulator ground truth.

How far the estimated pose of each forklift (map -> base_footprint, EKF + AMCL) is from
the ground truth of the simulator (evaluation only: no robot uses the ground truth).

  source scripts/env.sh
  python3 scripts/loc_error.py --out /tmp/loc_error.csv     # stop with Ctrl-C or SIGTERM

One row at 5 Hz per robot: wall time (the stamp of the log lines), robot, estimated and true
x, y, yaw, the position error (m) and the heading error (deg). `--summary FILE [FROM TO]` prints
the median, 95th percentile and maximum of a recorded file (optionally for a time window).
"""

import argparse
import csv
import math
import signal
import statistics
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

ROBOTS = ('forklift_1', 'forklift_2')


def yaw_of(q):
    """Return the yaw of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    """Compare the TF pose of each robot with its ground-truth odometry."""

    def __init__(self, out):
        super().__init__('loc_error')
        self.file = open(out, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['t', 'robot', 'x', 'y', 'yaw', 'gx', 'gy', 'gyaw', 'err_m',
                              'err_deg'])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.truth = {}
        for rid in ROBOTS:
            self.create_subscription(Odometry, f'/{rid}/ground_truth/odom',
                                     lambda m, rid=rid: self.truth.__setitem__(
                                         rid, (m.pose.pose.position.x, m.pose.pose.position.y,
                                               yaw_of(m.pose.pose.orientation))), 10)
        self.create_timer(0.2, self.sample)

    def sample(self):
        for rid in ROBOTS:
            gt = self.truth.get(rid)
            try:
                t = self.tf.lookup_transform('map', f'{rid}/base_footprint', rclpy.time.Time())
            except Exception:       # no transform yet
                continue
            if gt is None:
                continue
            x, y = t.transform.translation.x, t.transform.translation.y
            yaw = yaw_of(t.transform.rotation)
            dyaw = math.degrees(math.atan2(math.sin(yaw - gt[2]), math.cos(yaw - gt[2])))
            self.writer.writerow([f'{time.time():.2f}', rid, f'{x:.4f}', f'{y:.4f}',
                                  f'{yaw:.4f}', f'{gt[0]:.4f}', f'{gt[1]:.4f}', f'{gt[2]:.4f}',
                                  f'{math.hypot(x - gt[0], y - gt[1]):.4f}', f'{abs(dyaw):.2f}'])
        self.file.flush()


def summary(path, start=None, end=None):
    """Print the median, 95th percentile and maximum error of each robot."""
    rows = {}
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            t = float(r['t'])
            if (start is None or t >= start) and (end is None or t <= end):
                rows.setdefault(r['robot'], []).append((float(r['err_m']), float(r['err_deg'])))
    for rid, values in sorted(rows.items()):
        pos = sorted(v[0] for v in values)
        yaw = sorted(v[1] for v in values)
        p95 = int(0.95 * (len(pos) - 1))
        print(f'{rid}: {len(pos)} samples, position error median '
              f'{100 * statistics.median(pos):.1f} cm, 95% {100 * pos[p95]:.1f} cm, '
              f'max {100 * pos[-1]:.1f} cm; heading median {statistics.median(yaw):.2f} deg, '
              f'95% {yaw[p95]:.2f} deg, max {yaw[-1]:.2f} deg')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', default='loc_error.csv')
    parser.add_argument('--summary', nargs='+', metavar='FILE [FROM TO]',
                        help='print the statistics of a recorded file instead of recording')
    args = parser.parse_args()
    if args.summary:
        window = [float(v) for v in args.summary[1:3]]
        summary(args.summary[0], *window)
        return
    rclpy.init()
    node = Recorder(args.out)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.file.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
