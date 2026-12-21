"""Tests of the judgement of repeated mission runs (no ROS, no simulator)."""

import math

from forklift_task_manager.mission_config import default_mission_path, load_mission
from forklift_test.regression import (format_table, judge, load_targets, parse_person_output,
                                      pose_error, worst)
import pytest

GOOD = """results in /tmp/x
mission: MISSION_COMPLETE, delivered 2/2, 245 s, 55 conflicts
person: 225 s recorded, states (s): rest 8, walk 110
shortest distance to a forklift: 0.35 m; within 1.5 m for 41 s
near misses (< 0.5 m from the outline of a forklift): 1.5 s
touching (< 0.25 m from the outline): 0.0 s
RESULT: PASS (the person never was inside a forklift)
"""


def test_the_report_of_a_good_run_is_read():
    r = parse_person_output(GOOD)
    assert r['state'] == 'MISSION_COMPLETE' and (r['delivered'], r['tasks']) == (2, 2)
    assert r['seconds'] == 245.0 and r['conflicts'] == 55
    assert r['nearest_m'] == 0.35 and r['near_s'] == 1.5 and r['touching_s'] == 0.0


def test_a_run_without_a_record_has_no_numbers_of_the_mission():
    r = parse_person_output('mission: no record in time\ntouching (< 0.25 m from the outline): '
                            '3.5 s\n')
    assert r['state'] == 'no record in time' and r['delivered'] is None
    assert r['touching_s'] == 3.5


def test_a_failed_mission_is_read():
    r = parse_person_output('mission: MISSION_FAILED, delivered 1/2, 252 s, 31 conflicts\n')
    assert r['state'] == 'MISSION_FAILED' and r['delivered'] == 1


def test_the_target_of_the_big_load_is_the_centre_of_its_destinations():
    mission = load_mission(default_mission_path().replace('warehouse_mission.yaml',
                                                          'warehouse_mission_carry.yaml'))
    t = load_targets(mission)
    assert list(t) == ['load_big_1']
    x, y, yaw = t['load_big_1']
    assert (x, y) == pytest.approx((0.0, 5.3)) and yaw == pytest.approx(-math.pi / 2, abs=1e-3)


def test_normal_boxes_have_their_destinations_as_targets():
    mission = load_mission(default_mission_path())
    t = load_targets(mission)
    assert t['load_box_a'] == pytest.approx((-3.0, 5.3, -1.5708))


def test_pose_error_wraps_the_angle():
    cm, deg = pose_error((0.03, 0.04, math.radians(179)), (0.0, 0.0, math.radians(-179)))
    assert cm == pytest.approx(5.0) and deg == pytest.approx(2.0)


def test_a_good_run_passes_and_each_fault_has_a_reason():
    ok = parse_person_output(GOOD)
    assert judge(ok, {'load_big_1': (4.0, 2.0)}) == []
    assert 'off the target' in judge(ok, {'load_big_1': (12.0, 2.0)})[0]
    assert 'off the target' in judge(ok, {'load_big_1': (4.0, 6.0)})[0]
    assert 'no ground truth' in judge(ok, {'load_big_1': None})[0]
    contact = dict(ok, touching_s=2.0)
    assert 'in contact' in judge(contact, {'load_big_1': (1.0, 1.0)})[0]
    assert judge(contact, {'load_big_1': (1.0, 1.0)}, person=False) == []
    half = dict(ok, delivered=1)
    assert 'delivered 1/2' in judge(half, {})[0]
    failed = parse_person_output('mission: MISSION_FAILED, delivered 0/2, 9 s, 1 conflicts\n')
    assert 'MISSION_FAILED' in judge(failed, {})[0]
    assert 'no result' in judge({}, {})[0]


def test_worst_error_ignores_loads_without_truth():
    assert worst({'a': (3.0, 1.0), 'b': (2.0, 4.0), 'c': None}) == (3.0, 4.0)
    assert worst({'a': None}) is None


def test_the_table_counts_the_passing_runs():
    ok = parse_person_output(GOOD)
    rows = [{'run': 1, 'report': ok, 'errors': {'load_big_1': (2.0, 1.0)}, 'why': []},
            {'run': 2, 'report': dict(ok, state='MISSION_FAILED', delivered=1),
             'errors': {'load_big_1': (2.0, 1.0)}, 'why': ['mission MISSION_FAILED']}]
    text = format_table(rows)
    assert '1/2 runs pass' in text and 'PASS' in text and 'FAIL' in text
    assert 'median 245 s' in text
