"""
Judge repeated mission runs (no ROS, no simulator): the logic of scripts/regress.py.

One run gives the output of scripts/person_test.py (the mission result and the distances of the
person to the forklifts) and the final ground-truth pose of each load (scripts/load_truth.py).
`judge` says if the run passes; `format_table` makes the table of many runs. The ground truth
is for the evaluation only: no robot uses it.
"""

import math
import re

# a run passes if every load is within these limits of its target
MAX_ERROR_CM = 10.0
MAX_YAW_DEG = 5.0

MISSION = re.compile(r'^mission: (?P<state>\w+(?: \w+)*?)'
                     r'(?:, delivered (?P<done>\d+)/(?P<all>\d+), '
                     r'(?P<seconds>[0-9.]+) s, (?P<conflicts>\d+) conflicts)?\s*$', re.M)
NEAREST = re.compile(r'^shortest distance to a forklift: (?P<m>[0-9.]+) m', re.M)
TOUCHING = re.compile(r'^touching \(< [0-9.]+ m from the outline\): (?P<s>[0-9.]+) s', re.M)
NEAR = re.compile(r'^near misses \(< [0-9.]+ m from the outline of a forklift\): (?P<s>[0-9.]+) s',
                  re.M)


def wrap(a):
    """Return the angle in -pi..pi."""
    return math.atan2(math.sin(a), math.cos(a))


def parse_person_output(text):
    """
    Read the report of scripts/person_test.py.

    Return a dict: state ('MISSION_COMPLETE', ..., 'no record in time'), delivered, tasks,
    seconds, conflicts, nearest_m, near_s, touching_s (None for what the text does not have).
    """
    out = {'state': None, 'delivered': None, 'tasks': None, 'seconds': None, 'conflicts': None,
           'nearest_m': None, 'near_s': None, 'touching_s': None}
    m = MISSION.search(text)
    if m:
        out['state'] = m.group('state')
        if m.group('done') is not None:
            out.update(delivered=int(m.group('done')), tasks=int(m.group('all')),
                       seconds=float(m.group('seconds')), conflicts=int(m.group('conflicts')))
    for key, rx, group in (('nearest_m', NEAREST, 'm'), ('touching_s', TOUCHING, 's'),
                           ('near_s', NEAR, 's')):
        m = rx.search(text)
        if m:
            out[key] = float(m.group(group))
    return out


def load_targets(mission):
    """
    Return {ground-truth topic name: (x, y, yaw)}: where each load must stand at the end.

    A joint load stands with its centre (the mean of the destinations of its parts) at the
    heading of the destinations. A normal box stands at its destination. The topic of a load
    is `/ground_truth/loads/load_<name>` with the lower case id (the box or the joint load).
    """
    targets, parts = {}, set()
    for jl in mission.joint_loads:
        poses = [mission.destinations[mission.box(b).destination].pose for b in jl.parts]
        centre = (sum(p.x for p in poses) / len(poses), sum(p.y for p in poses) / len(poses))
        targets[f'load_{jl.load_id.lower()}'] = (*centre, poses[0].yaw)
        parts.update(jl.parts)
    for box in mission.boxes:
        if box.box_id not in parts:
            p = mission.destinations[box.destination].pose
            targets[f'load_{box.box_id.lower()}'] = (p.x, p.y, p.yaw)
    return targets


def pose_error(truth, target):
    """Return (distance in cm, heading difference in degrees) of a pose (x, y, yaw) to a target."""
    return (100.0 * math.hypot(truth[0] - target[0], truth[1] - target[1]),
            abs(math.degrees(wrap(truth[2] - target[2]))))


def judge(report, errors, max_cm=MAX_ERROR_CM, max_deg=MAX_YAW_DEG, person=True):
    """
    Return the list of reasons why a run fails (empty = it passes).

    report: the dict of parse_person_output; errors: {load: (cm, deg) or None (not seen)}.
    """
    why = []
    if report.get('state') != 'MISSION_COMPLETE':
        why.append(f'mission {report.get("state") or "has no result"}')
    elif report.get('delivered') != report.get('tasks'):
        why.append(f'delivered {report.get("delivered")}/{report.get("tasks")}')
    for load, err in sorted(errors.items()):
        if err is None:
            why.append(f'{load}: no ground truth')
        elif err[0] > max_cm or err[1] > max_deg:
            why.append(f'{load}: {err[0]:.1f} cm / {err[1]:.1f} deg off the target')
    if person and (report.get('touching_s') or 0.0) > 0.0:
        why.append(f'the person was in contact for {report["touching_s"]:.1f} s')
    return why


def worst(errors):
    """Return the largest (cm, deg) of the errors that exist, or None."""
    seen = [e for e in errors.values() if e is not None]
    return (max(e[0] for e in seen), max(e[1] for e in seen)) if seen else None


def format_table(rows):
    """Return the text table of the runs (dicts with run, report, errors, why) and a summary."""
    lines = [f'{"run":>3} {"result":<6} {"state":<16} {"deliv":>5} {"time s":>7} {"conf":>4} '
             f'{"err cm":>6} {"yaw":>5} {"nearest m":>9} {"touch s":>7}  reasons']
    for r in rows:
        rep, w = r['report'], worst(r['errors'])
        deliv = (f'{rep["delivered"]}/{rep["tasks"]}' if rep.get('delivered') is not None
                 else '-')
        lines.append(
            f'{r["run"]:>3} {"PASS" if not r["why"] else "FAIL":<6} '
            f'{(rep.get("state") or "-"):<16} {deliv:>5} '
            f'{_num(rep.get("seconds"), 0):>7} {_num(rep.get("conflicts"), 0):>4} '
            f'{_num(w[0] if w else None, 1):>6} {_num(w[1] if w else None, 1):>5} '
            f'{_num(rep.get("nearest_m"), 2):>9} {_num(rep.get("touching_s"), 1):>7}  '
            + '; '.join(r['why']))
    passed = sum(1 for r in rows if not r['why'])
    times = [r['report']['seconds'] for r in rows
             if not r['why'] and r['report'].get('seconds') is not None]
    lines.append('')
    lines.append(f'{passed}/{len(rows)} runs pass' + (
        f'; time of the passing runs: median {sorted(times)[len(times) // 2]:.0f} s, '
        f'range {min(times):.0f} to {max(times):.0f} s' if times else ''))
    return '\n'.join(lines)


def _num(value, digits):
    return '-' if value is None else f'{value:.{digits}f}'
