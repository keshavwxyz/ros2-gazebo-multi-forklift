#!/usr/bin/env python3
"""
Run a mission many times and say if it still works (a regression check with one command).

Prepare the shell (a clean ROS environment with this workspace, docs/experiments.md):
  source scripts/env.sh
Then, for example:
  python3 scripts/regress.py --mission carry --world open --runs 5
  python3 scripts/regress.py --mission default --runs 3 --out ~/results/before
  python3 scripts/regress.py --mission carry --world open --runs 2 --hook PLACE=BOX_M1
  python3 scripts/regress.py --mission carry --world open --runs 2 --cancel-nav

Each run is scripts/person_test.py (the fleet mission in Gazebo with a person who walks in the
hall) and a recorder of the ground-truth pose of the loads (scripts/load_truth.py, evaluation
only). A run passes if the mission is MISSION_COMPLETE with all boxes delivered, each load stands
within 10 cm and 5 degrees of its target, and the person never was in contact with a forklift
(forklift_test/regression.py has the rules). The table and the files (regress.csv,
regress.json, each run's directory with launch.log) stay in the output directory. The exit code
is 1 if any run fails.

Faults for testing the recovery of the fleet (all off by default):
  --hook STEP=BOX     the first try of STEP (PICKUP | PLACE | VERIFY) of BOX fails
                      (FORKLIFT_TEST_FAIL_FIRST_<STEP>, docs/two_robot_carry.md)
  --cancel-nav        the Nav2 goal of forklift_1 is cancelled 20 s after it starts to carry
"""

import argparse
import csv
import datetime
import json
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

from forklift_task_manager.mission_config import default_mission_path, load_mission
from forklift_test.regression import (format_table, judge, load_targets, parse_person_output,
                                      pose_error)

ROOT = pathlib.Path(__file__).resolve().parents[1]
CARRY_LINE = 'forklift_1.mission_manager]: PICKUP -> NAVIGATE_TO_DESTINATION'
FIELDS = ('run', 'result', 'state', 'delivered', 'tasks', 'seconds', 'conflicts', 'error_cm',
          'error_deg', 'nearest_m', 'touching_s', 'reasons')


def mission_path(name):
    """Return the path of a mission: default, a variant name (carry, racks) or a file."""
    if name in ('', 'default'):
        return default_mission_path()
    if os.path.sep in name or name.endswith('.yaml'):
        return os.path.expanduser(name)
    return str(pathlib.Path(default_mission_path()).with_name(f'warehouse_mission_{name}.yaml'))


def cancel_nav_later(launch_log, done):
    """Cancel the Nav2 goal of forklift_1 once the carry to the destination is under way."""
    while not done.is_set():
        try:
            if CARRY_LINE in pathlib.Path(launch_log).read_text(errors='replace'):
                break
        except OSError:
            pass
        done.wait(2.0)
    if done.wait(20.0):
        return
    for _ in range(40):          # until a goal is active (the answer lists the goals it cancels)
        out = subprocess.run(
            ['ros2', 'service', 'call', '/forklift_1/navigate_to_pose/_action/cancel_goal',
             'action_msgs/srv/CancelGoal', '{}'], capture_output=True, text=True, check=False)
        if 'goals_canceling=[]' not in out.stdout:
            return
        if done.wait(1.5):
            return


def one_run(args, index, out_dir, targets):
    """Run once. Return (report, errors, text of the person test)."""
    run_dir = out_dir / f'run_{index:02d}'
    truth_file = run_dir.with_suffix('.truth.json')
    env = dict(os.environ)
    for hook in args.hook:
        step, _, box = hook.partition('=')
        env[f'FORKLIFT_TEST_FAIL_FIRST_{step.upper()}'] = box
    recorder = subprocess.Popen(
        [sys.executable, str(ROOT / 'scripts' / 'load_truth.py'), '--mission', args.mission,
         '--out', str(truth_file)], env=env, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)
    done, thread = threading.Event(), None
    if args.cancel_nav:
        thread = threading.Thread(target=cancel_nav_later, args=(run_dir / 'launch.log', done),
                                  daemon=True)
        thread.start()
    try:
        cmd = [sys.executable, str(ROOT / 'scripts' / 'person_test.py'), '--mission', args.mission,
               '--world', args.world, '--timeout', str(args.timeout), '--out', str(run_dir)]
        if args.walker:
            cmd += ['--walker', args.walker]
        if args.people is not None:
            cmd += ['--people', str(args.people)]
        if args.walker_args:
            cmd += [f'--walker-args={args.walker_args}']
        proc = subprocess.run(cmd, env=env, capture_output=True, text=True, check=False)
        text = proc.stdout + proc.stderr
    finally:
        done.set()
        recorder.send_signal(signal.SIGTERM)
        try:
            recorder.wait(timeout=10)
        except subprocess.TimeoutExpired:
            recorder.kill()
    (out_dir / f'run_{index:02d}.txt').write_text(text, encoding='utf-8')
    try:
        truth = json.loads(truth_file.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        truth = {}
    errors = {name: (pose_error(truth[name], target) if name in truth else None)
              for name, target in targets.items()}
    return parse_person_output(text), errors, text


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--mission', default='default', help='default | carry | racks | ...')
    parser.add_argument('--world', default='default',
                        help='default | open | columns | big | the name of a world')
    parser.add_argument('--runs', type=int, default=3)
    parser.add_argument('--timeout', type=float, default=400.0, help='s of wall time for a run')
    parser.add_argument('--out', default='', help='output directory (default: a new one in '
                        '~/.ros/forklift_regress)')
    parser.add_argument('--hook', action='append', default=[], metavar='STEP=BOX',
                        help='fail the first try of STEP (PICKUP|PLACE|VERIFY) of BOX')
    parser.add_argument('--people', type=int, default=None,
                        help='number of roaming people (default of person_test.py: 3)')
    parser.add_argument('--walker', default='',
                        help='person_roamer.py (default: random goals in the whole hall) or '
                             'person_walker.py (to and fro on one line)')
    parser.add_argument('--walker-args', default='',
                        help='more arguments of the person script, for example "--ax -15 --bx 15"')
    parser.add_argument('--cancel-nav', action='store_true',
                        help='cancel the Nav2 goal of forklift_1 during the carry')
    args = parser.parse_args()
    for hook in args.hook:
        if hook.partition('=')[0].upper() not in ('PICKUP', 'PLACE', 'VERIFY') or '=' not in hook:
            parser.error(f'--hook {hook!r}: use STEP=BOX with STEP PICKUP, PLACE or VERIFY')
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out_dir = pathlib.Path(args.out or f'~/.ros/forklift_regress/{args.mission}_{stamp}')
    out_dir = out_dir.expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    targets = load_targets(load_mission(mission_path(args.mission)))
    rows = []
    try:
        for index in range(1, args.runs + 1):
            print(f'run {index}/{args.runs} ...', flush=True)
            report, errors, _ = one_run(args, index, out_dir, targets)
            why = judge(report, errors)
            rows.append({'run': index, 'report': report, 'errors': errors, 'why': why})
            print(format_table(rows[-1:]).split('\n')[1], flush=True)
    except KeyboardInterrupt:
        print('stopped: the runs so far are judged')
    table = format_table(rows)
    print('\n' + table)
    (out_dir / 'regress.txt').write_text(table + '\n', encoding='utf-8')
    with open(out_dir / 'regress.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for r in rows:
            rep = r['report']
            seen = [e for e in r['errors'].values() if e is not None]
            writer.writerow([r['run'], 'PASS' if not r['why'] else 'FAIL', rep.get('state'),
                             rep.get('delivered'), rep.get('tasks'), rep.get('seconds'),
                             rep.get('conflicts'),
                             max((e[0] for e in seen), default=''),
                             max((e[1] for e in seen), default=''),
                             rep.get('nearest_m'), rep.get('touching_s'), '; '.join(r['why'])])
    (out_dir / 'regress.json').write_text(json.dumps(
        {'args': vars(args), 'time': stamp, 'runs': rows}, indent=1, default=str),
        encoding='utf-8')
    print(f'results in {out_dir}')
    time.sleep(0.1)
    sys.exit(1 if any(r['why'] for r in rows) or not rows else 0)


if __name__ == '__main__':
    main()
