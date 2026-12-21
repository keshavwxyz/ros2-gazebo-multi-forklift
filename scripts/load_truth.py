#!/usr/bin/env python3
"""
Record the last ground-truth pose of the loads of a mission (for scripts/regress.py).

  python3 scripts/load_truth.py --mission carry --out /tmp/truth.json

It listens to /ground_truth/loads/load_<name> (the bridge of the simulator) and writes the last
pose of each load to a JSON file {"load_big_1": [x, y, yaw], ...} until it is stopped (SIGTERM or
Ctrl-C). This is for the evaluation only: no robot uses the ground truth.
"""

import argparse
import json
import math
import signal

from forklift_task_manager.mission_config import default_mission_path, load_mission
from forklift_test.regression import load_targets
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node


def yaw_of(q):
    """Return the yaw of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    """Keep the last pose of each load."""

    def __init__(self, names, out):
        super().__init__('load_truth')
        self.out, self.poses = out, {}
        for name in names:
            self.create_subscription(PoseStamped, f'/ground_truth/loads/{name}',
                                     lambda m, name=name: self.poses.__setitem__(
                                         name, [m.pose.position.x, m.pose.position.y,
                                                yaw_of(m.pose.orientation)]), 10)
        self.create_timer(2.0, self.save)

    def save(self):
        """Write the file (every 2 s and at the end)."""
        with open(self.out, 'w', encoding='utf-8') as f:
            json.dump(self.poses, f)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--mission', default='default', help='default | carry | racks | ...')
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    path = default_mission_path()
    if args.mission not in ('', 'default'):
        path = path.replace('warehouse_mission.yaml', f'warehouse_mission_{args.mission}.yaml')
    rclpy.init()
    node = Recorder(list(load_targets(load_mission(path))), args.out)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()


if __name__ == '__main__':
    main()
