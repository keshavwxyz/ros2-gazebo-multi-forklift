#!/usr/bin/env python3
"""
Run a fleet mission several times in Gazebo and save the results as CSV files.

Prepare the shell (a clean ROS environment with this workspace, see docs/experiments.md):
  source scripts/env.sh
Then, for example:
  python3 scripts/run_experiments.py --mission racks_pick --runs 5
  python3 scripts/run_experiments.py --mission default --runs 3 --out ~/results/baseline

Each run: it stops a simulation that runs, starts `multi_sim.launch.py mission:=<mission>
start_mission:=true` (headless), waits for the record of the fleet coordinator
(~/.ros/forklift_missions/fleet_*.json), reads the ground truth of the loads (Gazebo, for the
evaluation only), stops the simulation, and appends one row to runs.csv, the rows of the tasks
to tasks.csv and the rows of the robots (distance, moving, stopped and idle time) to
robots.csv. The files are written after each run: a stopped experiment keeps its results.
The statistics: scripts/summarize_experiments.py <out directory>.
"""

import argparse
import csv
import datetime
import glob
import os
import pathlib
import subprocess
import sys
import time

from forklift_test.experiments import (ROBOT_FIELDS, RobotTracker, RUN_FIELDS, run_row,
                                       task_rows, TASK_FIELDS)
from forklift_task_manager.mission_config import default_mission_path, load_mission

ROOT = pathlib.Path(__file__).resolve().parents[1]
RECORD_DIR = os.path.expanduser('~/.ros/forklift_missions')


def mission_file(name):
    """Return the path of a mission: default, a variant name (racks, racks_pick) or a file."""
    if name in ('', 'default'):
        return default_mission_path()
    if os.path.sep in name or name.endswith('.yaml'):
        return os.path.expanduser(name)
    return str(pathlib.Path(default_mission_path()).with_name(f'warehouse_mission_{name}.yaml'))


def stop_simulation():
    subprocess.run(['bash', str(ROOT / 'scripts' / 'stop_sim.sh')], stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL, check=False)
    time.sleep(3.0)


class StatusListener:
    """Collect the heartbeats of the robots (position, speed, state) of a run."""

    def __init__(self, robots, boxes):
        import math
        import rclpy
        from forklift_interfaces.msg import RobotStatus
        from geometry_msgs.msg import PoseStamped
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('experiment_tracker')
        self.tracker = RobotTracker()
        self.truth = {}                 # box id -> (x, y, z, yaw) from Gazebo (evaluation only)
        for robot in robots:
            self.node.create_subscription(RobotStatus, f'/{robot}/fleet/robot_status',
                                          self.on_status, 10)

        def truth_callback(box):
            def f(msg):
                p, q = msg.pose.position, msg.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.truth[box] = (p.x, p.y, p.z, yaw)
            return f
        for box in boxes:
            self.node.create_subscription(
                PoseStamped, f'/ground_truth/loads/load_{box.lower()}', truth_callback(box), 10)

    def on_status(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.tracker.add(msg.robot_id, t, msg.x, msg.y, float(msg.speed), msg.state)

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def append_rows(path, fields, rows):
    new = not path.exists()
    with open(path, 'a', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        if new:
            writer.writeheader()
        writer.writerows(rows)


def one_run(index, args, mission, out):
    from forklift_test.experiments import load_record
    stop_simulation()
    before = set(glob.glob(os.path.join(RECORD_DIR, 'fleet_*.json')))
    log = out / f'run{index}.log'
    cmd = ['ros2', 'launch', 'forklift_bringup', 'multi_sim.launch.py',
           f'mission:={mission_file(args.mission)}', 'start_mission:=true',
           f'gui:={str(args.gui).lower()}']
    started = time.time()
    with open(log, 'w', encoding='utf-8') as f:
        proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    record_path = None
    listener = StatusListener(args.robots, [b.box_id for b in mission.boxes])
    try:
        while time.time() - started < args.timeout:
            new = sorted(set(glob.glob(os.path.join(RECORD_DIR, 'fleet_*.json'))) - before)
            if new:
                record_path = new[-1]
                break
            if proc.poll() is not None:
                print(f'  run {index}: the launch ended (see {log})')
                break
            listener.spin(2.0)
        wall = time.time() - started
        if record_path is None:
            row = {'run': index, 'mission': args.mission, 'final_state': 'TIMEOUT',
                   'duration_s': None, 'delivered': 0, 'tasks': len(mission.boxes),
                   'conflicts': None, 'wall_s': round(wall, 1), 'failure': 'no record in time'}
            append_rows(out / 'runs.csv', RUN_FIELDS, [row])
            return row
        listener.spin(2.0)
        record = load_record(record_path)
        truth = dict(listener.truth)
        if len(truth) < len(mission.boxes):
            print(f'  run {index}: ground truth of {len(truth)} of {len(mission.boxes)} boxes')
        destinations = {b.box_id: (mission.destinations[b.destination].pose.x,
                                   mission.destinations[b.destination].pose.y,
                                   mission.destinations[b.destination].pose.yaw)
                        for b in mission.boxes}
        row = run_row(record, index, args.mission, wall)
        append_rows(out / 'runs.csv', RUN_FIELDS, [row])
        append_rows(out / 'tasks.csv', TASK_FIELDS,
                    task_rows(record, index, args.mission, truth, destinations))
        append_rows(out / 'robots.csv', ROBOT_FIELDS, listener.tracker.rows(index, args.mission))
        return row
    finally:
        listener.close()
        stop_simulation()
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--mission', default='default',
                        help='default | racks | racks_pick | a path (default: default)')
    parser.add_argument('--runs', type=int, default=3)
    parser.add_argument('--timeout', type=float, default=600.0,
                        help='s of wall time for one run (default 600)')
    parser.add_argument('--out', default='',
                        help='output directory (default ~/.ros/forklift_experiments/<time>)')
    parser.add_argument('--gui', action='store_true', help='show the Gazebo window')
    parser.add_argument('--robots', nargs='+', default=['forklift_1', 'forklift_2'],
                        help='robot ids for the distance and idle time')
    args = parser.parse_args()
    mission = load_mission(mission_file(args.mission))
    out = pathlib.Path(os.path.expanduser(args.out) if args.out else os.path.join(
        os.path.expanduser('~/.ros/forklift_experiments'),
        datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + f'_{args.mission}'))
    out.mkdir(parents=True, exist_ok=True)
    print(f'mission {args.mission}: {len(mission.boxes)} boxes, {args.runs} runs, '
          f'results in {out}')
    for i in range(1, args.runs + 1):
        row = one_run(i, args, mission, out)
        print(f'  run {i}: {row["final_state"]}, delivered {row["delivered"]}/{row["tasks"]}, '
              f'{row["duration_s"]} s, conflicts {row["conflicts"]}')
    subprocess.run([sys.executable, str(ROOT / 'scripts' / 'summarize_experiments.py'),
                    str(out)], check=False)


if __name__ == '__main__':
    main()
