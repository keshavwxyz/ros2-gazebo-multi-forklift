"""
Analysis of mission experiments (Python only, no ROS, no simulator).

`scripts/run_experiments.py` runs a fleet mission several times in Gazebo. This module turns the
record of the fleet coordinator (the JSON file `fleet_*.json`) and the ground truth of the loads
into table rows, and the rows into statistics. `scripts/summarize_experiments.py` prints them.

The record of the coordinator gives the times in the ROS time of the simulation (s). The ground
truth (the pose of a load in Gazebo) is for the evaluation only: no robot uses it.
"""

import json
import math
import statistics

RUN_FIELDS = ['run', 'mission', 'final_state', 'duration_s', 'delivered', 'tasks', 'conflicts',
              'wall_s', 'failure']
ROBOT_FIELDS = ['run', 'mission', 'robot', 'distance_m', 'moving_s', 'stopped_s', 'idle_s']
TASK_FIELDS = ['run', 'mission', 'task', 'box', 'robot', 'state', 'assigned_s', 'picked_s',
               'delivered_s', 'duration_s', 'attempts', 'truth_error_cm', 'truth_yaw_deg',
               'truth_z_m']


class RobotTracker:
    """
    Distance, moving time, stopped time and idle time of each robot from its status messages.

    `add` takes the time (s), the position (map frame, AMCL), the speed (EKF) and the state of the
    heartbeat of a robot. A segment between two messages counts as:
      idle     the robot has no task (state IDLE),
      moving   the speed is above `MOVING` (the distance of the positions is added),
      stopped  it has a task and stands (handling a load, waiting for a different robot).
    The distance is added only while the robot moves: the position of a robot that stands jitters.
    Gaps longer than `MAX_GAP` s (a lost heartbeat) and jumps longer than `MAX_JUMP` m (a
    correction of the localization) are not counted.
    """

    MOVING = 0.05
    MAX_GAP = 5.0
    MAX_JUMP = 1.5

    def __init__(self):
        self.last = {}
        self.stats = {}

    def add(self, robot, t, x, y, speed, state):
        s = self.stats.setdefault(robot, {'distance_m': 0.0, 'moving_s': 0.0, 'stopped_s': 0.0,
                                          'idle_s': 0.0})
        last = self.last.get(robot)
        if last is not None and 0.0 < t - last[0] <= self.MAX_GAP:
            dt = t - last[0]
            if last[4] == 'IDLE':
                s['idle_s'] += dt
            elif last[3] > self.MOVING:
                s['moving_s'] += dt
                jump = math.hypot(x - last[1], y - last[2])
                if jump <= self.MAX_JUMP:
                    s['distance_m'] += jump
            else:
                s['stopped_s'] += dt
        self.last[robot] = (t, x, y, speed, state)

    def rows(self, run, mission):
        return [{'run': run, 'mission': mission, 'robot': robot,
                 **{k: round(v, 1) for k, v in s.items()}}
                for robot, s in sorted(self.stats.items())]


def load_record(path):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def first_time(record, task, state):
    """Return the time of the first transition of `task` to `state`, or None."""
    for e in record.get('task_log', []):
        if e['task'] == task and e['to'] == state:
            return e['t']
    return None


def last_robot(record, task):
    """Return the robot that did the task (the last transition with a robot), or ''."""
    robot = record.get('tasks', {}).get(task, {}).get('owner', '')
    if robot:
        return robot
    for e in reversed(record.get('task_log', [])):
        if e['task'] == task and e['robot'] and e['to'] in ('ASSIGNED', 'PICKED_UP', 'DELIVERED'):
            return e['robot']
    return ''


def truth_error(truth, destination):
    """
    Return (distance cm, yaw error deg, z m) of a load against its destination.

    truth: (x, y, z, yaw) of the load in Gazebo; destination: (x, y, yaw) from the mission.
    """
    x, y, z, yaw = truth
    dx, dy = x - destination[0], y - destination[1]
    dyaw = math.atan2(math.sin(yaw - destination[2]), math.cos(yaw - destination[2]))
    return 100.0 * math.hypot(dx, dy), math.degrees(dyaw), z


def run_row(record, run, mission, wall_s=0.0):
    tasks = record.get('tasks', {})
    delivered = sum(1 for t in tasks.values() if t['state'] == 'DELIVERED')
    return {'run': run, 'mission': mission, 'final_state': record.get('final_state', ''),
            'duration_s': round(record.get('ended', 0.0) - record.get('started', 0.0), 1),
            'delivered': delivered, 'tasks': len(tasks),
            'conflicts': record.get('conflicts_detected', 0), 'wall_s': round(wall_s, 1),
            'failure': (record.get('failure_reason', '') or '')[:160]}


def task_rows(record, run, mission, truth=None, destinations=None):
    """
    Return one row for each task of the record.

    truth: box id -> (x, y, z, yaw) in Gazebo; destinations: box id -> (x, y, yaw), both
    optional. The error is computed for the delivered boxes only.
    """
    rows = []
    for task, t in record.get('tasks', {}).items():
        assigned = first_time(record, task, 'ASSIGNED')
        picked = first_time(record, task, 'PICKED_UP')
        delivered = first_time(record, task, 'DELIVERED')
        row = {'run': run, 'mission': mission, 'task': task, 'box': t['box'],
               'robot': last_robot(record, task), 'state': t['state'],
               'assigned_s': assigned, 'picked_s': picked, 'delivered_s': delivered,
               'duration_s': (round(delivered - assigned, 1)
                              if assigned is not None and delivered is not None else None),
               'attempts': t.get('attempts', 0), 'truth_error_cm': None,
               'truth_yaw_deg': None, 'truth_z_m': None}
        box = t['box']
        if t['state'] == 'DELIVERED' and truth and destinations and box in truth \
                and box in destinations:
            cm, deg, z = truth_error(truth[box], destinations[box])
            row.update(truth_error_cm=round(cm, 1), truth_yaw_deg=round(deg, 1),
                       truth_z_m=round(z, 3))
        rows.append(row)
    return rows


def _stats(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {'n': len(values), 'mean': statistics.fmean(values),
            'median': statistics.median(values), 'min': min(values), 'max': max(values),
            'std': statistics.pstdev(values) if len(values) > 1 else 0.0}


def summarize(runs, tasks, robots=()):
    """
    Return the statistics of the rows (dictionaries as run_row and task_rows give them).

    The time statistics are for the runs in which all tasks were delivered. The success rate is
    the part of the runs that delivered all tasks.
    """
    ok = [r for r in runs if r['delivered'] == r['tasks'] and r['tasks'] > 0]
    by_robot = {}
    for t in tasks:
        if t['robot'] and t['duration_s'] is not None:
            by_robot.setdefault(t['robot'], []).append(t['duration_s'])
    return {
        'runs': len(runs), 'successful_runs': len(ok),
        'success_rate': (len(ok) / len(runs)) if runs else 0.0,
        'delivered_boxes': sum(r['delivered'] for r in runs),
        'all_boxes': sum(r['tasks'] for r in runs),
        'mission_time_s': _stats([r['duration_s'] for r in ok]),
        'conflicts': _stats([r['conflicts'] for r in runs]),
        'task_time_s': _stats([t['duration_s'] for t in tasks]),
        'task_time_by_robot_s': {k: _stats(v) for k, v in sorted(by_robot.items())},
        'placement_error_cm': _stats([t['truth_error_cm'] for t in tasks]),
        'placement_yaw_deg': _stats([abs(t['truth_yaw_deg']) for t in tasks
                                     if t['truth_yaw_deg'] is not None]),
        'robots': {name: {key: _stats([r[key] for r in robots if r['robot'] == name])
                          for key in ('distance_m', 'moving_s', 'stopped_s', 'idle_s')}
                   for name in sorted({r['robot'] for r in robots})},
    }


def format_summary(s):
    """Return the summary as text lines."""
    def line(name, st, unit, digits=1):
        if st is None:
            return f'  {name}: no data'
        d = digits
        return (f'  {name}: mean {st["mean"]:.{d}f} {unit}, median {st["median"]:.{d}f}, '
                f'min {st["min"]:.{d}f}, max {st["max"]:.{d}f}, std {st["std"]:.{d}f} '
                f'(n = {st["n"]})')
    out = [f'runs: {s["runs"]}, successful (all boxes delivered): {s["successful_runs"]} '
           f'({100 * s["success_rate"]:.0f} %), boxes {s["delivered_boxes"]}/{s["all_boxes"]}',
           line('mission time (successful runs)', s['mission_time_s'], 's'),
           line('conflicts per run', s['conflicts'], '', 1),
           line('task time (assigned -> delivered)', s['task_time_s'], 's')]
    for robot, st in s['task_time_by_robot_s'].items():
        out.append(line(f'  task time {robot}', st, 's'))
    for name, st in s.get('robots', {}).items():
        out.append(line(f'  {name} distance per run', st['distance_m'], 'm'))
        out.append(line(f'  {name} moving time', st['moving_s'], 's'))
        out.append(line(f'  {name} stopped with a task', st['stopped_s'], 's'))
        out.append(line(f'  {name} idle (no task)', st['idle_s'], 's'))
    out.append(line('placement error (ground truth)', s['placement_error_cm'], 'cm'))
    out.append(line('placement yaw error (ground truth)', s['placement_yaw_deg'], 'deg'))
    return out
