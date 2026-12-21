#!/usr/bin/env python3
"""
Headless test of the person layer: roaming people and the fleet, in Gazebo without a window.

Prepare the shell (a clean ROS environment with this workspace, see docs/experiments.md):
  source scripts/env.sh
Then:
  python3 scripts/person_test.py --mission default
  python3 scripts/person_test.py --mission racks_pick --out ~/results/person

It stops a running simulation, starts the fleet mission (headless), the pose bridge and the
people (3 by default, `--people N`; scripts/person_roamer.py: block figures that walk to random
places of the hall along planned routes and wait for forklifts; --walker person_walker.py: to and fro on one line),
waits for the mission record of the fleet coordinator, stops everything and prints what
happened: the shortest distance between the person and the forklifts, how long the person was
touching a forklift (the centre of the person less than 0.25 m from its outline), what the
forklift was doing then, the reactions of the coordinator (stops, pull overs) and the result of
the mission. The CSV of the person (10 Hz) and the log of the run stay in the output directory.
"""

import argparse
import collections
import csv
import datetime
import glob
import math
import os
import pathlib
import re
import signal
import subprocess
import sys
import time

from forklift_task_manager.mission_config import default_mission_path

ROOT = pathlib.Path(__file__).resolve().parents[1]
RECORD_DIR = os.path.expanduser('~/.ros/forklift_missions')
CONTACT = 0.25             # m from the outline of a forklift (the person has a radius of 0.25 m)
NEAR = 0.5                 # m: a near miss


def mission_file(name):
    if name in ('', 'default'):
        return default_mission_path()
    if os.path.sep in name or name.endswith('.yaml'):
        return os.path.expanduser(name)
    return str(pathlib.Path(default_mission_path()).with_name(f'warehouse_mission_{name}.yaml'))


def stop_simulation():
    subprocess.run(['bash', str(ROOT / 'scripts' / 'stop_sim.sh')], stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL, check=False)
    time.sleep(5.0)


def stop(proc, sig=signal.SIGINT, wait=15):
    if proc.poll() is None:
        proc.send_signal(sig)
        try:
            proc.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            proc.kill()


def spin_seconds(rows, robot):
    """Return the seconds that a robot turned on the spot (a forklift with long forks)."""
    seconds, last = 0.0, None
    for r in rows:
        x, y, yaw = float(r[robot + 'x']), float(r[robot + 'y']), float(r[robot + 'yaw'])
        if x == 0.0 and y == 0.0:
            last = None
            continue
        if last is not None:
            turn = abs(math.atan2(math.sin(yaw - last[2]), math.cos(yaw - last[2])))
            if turn > 0.02 and math.hypot(x - last[0], y - last[1]) < 0.012:   # > 0.2 rad/s
                seconds += 0.1
        last = (x, y, yaw)
    return seconds


def analyse(csv_paths, log_path):
    """
    Print the result and return the number of seconds in contact with a forklift.

    csv_paths: the logs of all people. The numbers are those of all people together (the time of
    the person line is the sum, the distance is the shortest of all).
    """
    per_person = [list(csv.DictReader(open(path, encoding='utf-8'))) for path in csv_paths]
    rows = [r for person in per_person for r in person]
    if not rows:
        print('no data of the person (did it start? see the log)')
        return None
    dt = 0.1
    dist = [float(r['distance']) for r in rows]
    contact = [r for r in rows if float(r['distance']) < CONTACT]
    near = [r for r in rows if float(r['distance']) < 1.5]
    miss = [r for r in rows if CONTACT <= float(r['distance']) < NEAR]
    states = collections.Counter(r['state'] for r in rows)
    if len(per_person) > 1:
        shortest = [min(float(r['distance']) for r in p) for p in per_person if p]
        print(f'people: {len(per_person)}; shortest distance of each: '
              + ', '.join(f'{d:.2f} m' for d in shortest))
    print(f'person: {len(rows) * dt:.0f} s recorded, states (s): '
          + ', '.join(f'{k} {v * dt:.0f}' for k, v in sorted(states.items())))
    print(f'shortest distance to a forklift: {min(dist):.2f} m; within 1.5 m for '
          f'{len(near) * dt:.0f} s')
    print('turning on the spot: forklift_1 %.0f s, forklift_2 %.0f s'
          % (spin_seconds(per_person[0], 'r1'), spin_seconds(per_person[0], 'r2')))
    print(f'near misses (< {NEAR} m from the outline of a forklift): {len(miss) * dt:.1f} s')
    print(f'touching (< {CONTACT} m from the outline): {len(contact) * dt:.1f} s')
    if contact:
        what = collections.Counter()
        for r in contact:
            robot = 'r1' if (float(r['px']) - float(r['r1x'])) ** 2 + (
                float(r['py']) - float(r['r1y'])) ** 2 < (float(r['px']) - float(r['r2x'])) ** 2 + (
                float(r['py']) - float(r['r2y'])) ** 2 else 'r2'
            what[(f'forklift_{robot[1]}', r[robot + 'state'], r['state'])] += 1
        for (robot, state, person), n in what.most_common(6):
            print(f'   {robot} was {state}, the person {person}: {n * dt:.1f} s')
    text = re.sub(r'\x1b\[[0-9;]*m', '', open(log_path, encoding='utf-8', errors='replace').read())
    print('coordinator: '
          f'{len(re.findall("stops for a person", text))} stops for a person, '
          f'{len(re.findall("pulls over to .* for a person", text))} pull overs for a person, '
          f'{len(re.findall("no place to pull over", text))} without a place')
    return len(contact) * dt


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--mission', default='default', help='default | racks | racks_pick | ...')
    parser.add_argument('--world', default='default', help='default | open | columns')
    parser.add_argument('--timeout', type=float, default=540.0, help='s of wall time')
    parser.add_argument('--out', default='', help='output directory')
    parser.add_argument('--walker-args', default='', help='more arguments of the person script')
    parser.add_argument('--people', type=int, default=3,
                        help='number of people, 0 for none (only the roamer: each one has its own goals)')
    parser.add_argument('--walker', default='person_roamer.py',
                        help='person_roamer.py (random goals in the whole hall) or '
                             'person_walker.py (to and fro on one line)')
    args = parser.parse_args()
    out = pathlib.Path(os.path.expanduser(args.out) if args.out else os.path.join(
        os.path.expanduser('~/.ros/forklift_experiments'),
        datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + '_person'))
    out.mkdir(parents=True, exist_ok=True)
    log, person_csv = out / 'launch.log', out / 'person.csv'
    stop_simulation()
    before = set(glob.glob(os.path.join(RECORD_DIR, 'fleet_*.json')))
    logfile = open(log, 'w', encoding='utf-8')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'forklift_bringup', 'multi_sim.launch.py',
         f'mission:={mission_file(args.mission)}', f'world:={args.world}',
         'start_mission:=true', 'gui:=false'],
        stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
    time.sleep(25.0)
    bridge = subprocess.Popen(
        ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
         '/world/warehouse/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    time.sleep(3.0)
    roamer = 'roamer' in args.walker
    count = max(0, args.people) if roamer else 1
    seed0 = int(time.time()) % 100000
    walkers, person_csvs = [], []
    for i in range(count):
        csv_path = person_csv if i == 0 else out / f'person_{i + 1}.csv'
        person_csvs.append(csv_path)
        extra = (['--world', args.world, '--mission-file', mission_file(args.mission),
                  '--name', 'person_block' if i == 0 else f'person_block_{i + 1}',
                  '--seed', str(seed0 + 7919 * i)] if roamer else [])
        walkers.append(subprocess.Popen(
            [sys.executable, str(ROOT / 'scripts' / args.walker), '--log', str(csv_path)]
            + extra + args.walker_args.split(),
            stdout=open(out / ('walker.log' if i == 0 else f'walker_{i + 1}.log'), 'w',
                        encoding='utf-8'),
            stderr=subprocess.STDOUT, start_new_session=True))
    started, record = time.time(), None
    try:
        while time.time() - started < args.timeout:
            new = sorted(set(glob.glob(os.path.join(RECORD_DIR, 'fleet_*.json'))) - before)
            if new:
                record = new[-1]
                break
            if launch.poll() is not None:
                print('the launch ended (see launch.log)')
                break
            time.sleep(2.0)
        time.sleep(5.0)
    finally:
        for walker in walkers:
            stop(walker)
        stop(bridge)
        stop_simulation()
        stop(launch, wait=20)
        logfile.close()
    print(f'results in {out}')
    if record:
        import json
        rec = json.load(open(record, encoding='utf-8'))
        tasks = rec.get('tasks', {})
        done = sum(1 for t in tasks.values() if t['state'] == 'DELIVERED')
        print(f'mission: {rec.get("final_state")}, delivered {done}/{len(tasks)}, '
              f'{rec.get("ended", 0) - rec.get("started", 0):.0f} s, '
              f'{rec.get("conflicts_detected", 0)} conflicts')
    else:
        print('mission: no record in time')
    contact = (analyse([c for c in person_csvs if c.exists()], log)
               if person_csv.exists() else None)
    ok = record is not None and (contact == 0.0 or count == 0)
    print('RESULT:', 'PASS (the person never was inside a forklift)' if ok else 'FAIL')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
