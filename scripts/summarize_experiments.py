#!/usr/bin/env python3
"""
Print the statistics of the experiments of scripts/run_experiments.py and save plots.

  python3 scripts/summarize_experiments.py ~/.ros/forklift_experiments/<directory> [more ...]

Each directory has runs.csv and tasks.csv. With several directories, the rows are joined (for
example, two sessions of one mission). The plots (summary.png: the mission time of each run and
the placement error of each box) need matplotlib; without it, only the text is printed. The
text is also written to summary.txt in the first directory.
"""

import csv
import os
import pathlib
import sys

from forklift_test.experiments import format_summary, summarize

NUMBER = ('duration_s', 'assigned_s', 'picked_s', 'delivered_s', 'truth_error_cm',
          'truth_yaw_deg', 'truth_z_m', 'wall_s')
INTEGER = ('run', 'delivered', 'tasks', 'conflicts', 'attempts')
NUMBER_ROBOT = ('distance_m', 'moving_s', 'stopped_s', 'idle_s')


def read_rows(path):
    rows = []
    if not path.exists():
        return rows
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            for k in NUMBER + NUMBER_ROBOT:
                if k in row:
                    row[k] = float(row[k]) if row[k] not in ('', 'None') else None
            for k in INTEGER:
                if k in row:
                    row[k] = int(float(row[k])) if row[k] not in ('', 'None') else 0
            rows.append(row)
    return rows


def plot(runs, tasks, path):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib is not installed: no plot')
        return
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 3.8))
    done = [r for r in runs if r['duration_s'] is not None]
    colors = ['#1b7f3b' if r['delivered'] == r['tasks'] else '#b3261e' for r in done]
    a.bar([str(r['run']) for r in done], [r['duration_s'] for r in done], color=colors)
    a.set_xlabel('run')
    a.set_ylabel('mission time (s)')
    a.set_title('Mission time (red: not all boxes delivered)')
    errors = [(t['box'], t['truth_error_cm']) for t in tasks if t['truth_error_cm'] is not None]
    boxes = sorted({box for box, _ in errors})
    if boxes:
        b.boxplot([[e for box, e in errors if box == name] for name in boxes], labels=boxes)
        b.set_ylabel('placement error (cm, ground truth)')
        b.set_title('Placement error of each box')
    else:
        b.text(0.5, 0.5, 'no ground truth data', ha='center', va='center')
        b.set_axis_off()
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(f'plot: {path}')


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    dirs = [pathlib.Path(os.path.expanduser(a)) for a in sys.argv[1:]]
    runs, tasks, robots = [], [], []
    for d in dirs:
        runs += read_rows(d / 'runs.csv')
        tasks += read_rows(d / 'tasks.csv')
        robots += read_rows(d / 'robots.csv')
    text = '\n'.join(['Experiments: ' + ', '.join(str(d) for d in dirs)] +
                     format_summary(summarize(runs, tasks, robots)))
    print(text)
    (dirs[0] / 'summary.txt').write_text(text + '\n', encoding='utf-8')
    if runs:
        plot(runs, tasks, dirs[0] / 'summary.png')


if __name__ == '__main__':
    main()
