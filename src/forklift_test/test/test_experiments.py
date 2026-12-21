"""Tests of the analysis of the mission experiments (no ROS, no simulator)."""

import math

from forklift_test.experiments import (first_time, format_summary, last_robot, run_row,
                                       summarize, task_rows, truth_error)
import pytest

RECORD = {
    'final_state': 'MISSION_FAILED', 'started': 10.0, 'ended': 150.5, 'conflicts_detected': 3,
    'failure_reason': 'BOX_C: HELD (lost the load)',
    'tasks': {
        'task_BOX_A': {'box': 'BOX_A', 'state': 'DELIVERED', 'owner': 'forklift_1',
                       'attempts': 1, 'qr_destination': 'SHELF_01', 'last_confirmed': ''},
        'task_BOX_B': {'box': 'BOX_B', 'state': 'DELIVERED', 'owner': 'forklift_2',
                       'attempts': 1, 'qr_destination': 'SHELF_03', 'last_confirmed': ''},
        'task_BOX_C': {'box': 'BOX_C', 'state': 'HELD', 'owner': '', 'attempts': 1,
                       'qr_destination': '', 'last_confirmed': ''}},
    'task_log': [
        {'t': 11.0, 'task': 'task_BOX_A', 'from': 'AVAILABLE', 'to': 'ASSIGNED',
         'robot': 'forklift_1', 'reason': ''},
        {'t': 40.0, 'task': 'task_BOX_A', 'from': 'ASSIGNED', 'to': 'PICKED_UP',
         'robot': 'forklift_1', 'reason': ''},
        {'t': 90.0, 'task': 'task_BOX_A', 'from': 'PICKED_UP', 'to': 'DELIVERED',
         'robot': 'forklift_1', 'reason': ''},
        {'t': 12.0, 'task': 'task_BOX_B', 'from': 'AVAILABLE', 'to': 'ASSIGNED',
         'robot': 'forklift_2', 'reason': ''},
        {'t': 60.5, 'task': 'task_BOX_B', 'from': 'PICKED_UP', 'to': 'DELIVERED',
         'robot': 'forklift_2', 'reason': ''},
        {'t': 13.0, 'task': 'task_BOX_C', 'from': 'AVAILABLE', 'to': 'ASSIGNED',
         'robot': 'forklift_2', 'reason': ''}],
}


def test_times_and_robots_come_from_the_task_log():
    assert first_time(RECORD, 'task_BOX_A', 'PICKED_UP') == 40.0
    assert first_time(RECORD, 'task_BOX_B', 'PICKED_UP') is None
    assert last_robot(RECORD, 'task_BOX_A') == 'forklift_1'
    assert last_robot(RECORD, 'task_BOX_C') == 'forklift_2'        # no owner: the task log


def test_the_error_of_a_load_against_its_destination():
    cm, deg, z = truth_error((1.03, 2.04, 0.3, -1.5708 + math.radians(2)), (1.0, 2.0, -1.5708))
    assert cm == pytest.approx(5.0, abs=0.01) and deg == pytest.approx(2.0, abs=0.01)
    assert z == 0.3
    # the yaw difference is wrapped to -180..180
    assert truth_error((0, 0, 0, math.radians(179)), (0, 0, math.radians(-179)))[1] == \
        pytest.approx(-2.0, abs=1e-6)


def test_run_row_summarizes_the_record():
    row = run_row(RECORD, 3, 'racks', wall_s=300.04)
    assert (row['run'], row['mission'], row['final_state']) == (3, 'racks', 'MISSION_FAILED')
    assert (row['duration_s'], row['delivered'], row['tasks'], row['conflicts']) == \
        (140.5, 2, 3, 3)
    assert row['wall_s'] == 300.0 and 'HELD' in row['failure']


def test_task_rows_have_times_durations_and_the_truth_error_of_delivered_boxes_only():
    truth = {'BOX_A': (-3.03, 5.3, 0.25, -1.5708), 'BOX_C': (9.0, 9.0, 0.0, 0.0)}
    dest = {'BOX_A': (-3.0, 5.3, -1.5708), 'BOX_C': (0.0, 5.3, -1.5708)}
    rows = {r['box']: r for r in task_rows(RECORD, 1, 'default', truth, dest)}
    assert rows['BOX_A']['duration_s'] == 79.0 and rows['BOX_A']['picked_s'] == 40.0
    assert rows['BOX_A']['truth_error_cm'] == pytest.approx(3.0, abs=0.01)
    assert rows['BOX_A']['truth_z_m'] == 0.25
    assert rows['BOX_B']['duration_s'] == 48.5 and rows['BOX_B']['truth_error_cm'] is None
    assert rows['BOX_C']['duration_s'] is None and rows['BOX_C']['truth_error_cm'] is None
    assert [r['task'] for r in task_rows(RECORD, 1, 'default')] == list(RECORD['tasks'])


def test_summarize_counts_only_complete_runs_for_the_mission_time():
    runs = [{'run': 1, 'mission': 'm', 'final_state': 'MISSION_COMPLETE', 'duration_s': 100.0,
             'delivered': 3, 'tasks': 3, 'conflicts': 2},
            {'run': 2, 'mission': 'm', 'final_state': 'MISSION_COMPLETE', 'duration_s': 120.0,
             'delivered': 3, 'tasks': 3, 'conflicts': 4},
            {'run': 3, 'mission': 'm', 'final_state': 'MISSION_FAILED', 'duration_s': 500.0,
             'delivered': 1, 'tasks': 3, 'conflicts': 9}]
    tasks = [{'robot': 'forklift_1', 'duration_s': 60.0, 'truth_error_cm': 2.0,
              'truth_yaw_deg': -1.0},
             {'robot': 'forklift_2', 'duration_s': 40.0, 'truth_error_cm': 6.0,
              'truth_yaw_deg': 3.0},
             {'robot': 'forklift_2', 'duration_s': None, 'truth_error_cm': None,
              'truth_yaw_deg': None}]
    s = summarize(runs, tasks)
    assert (s['runs'], s['successful_runs']) == (3, 2)
    assert s['success_rate'] == pytest.approx(2 / 3)
    assert (s['delivered_boxes'], s['all_boxes']) == (7, 9)
    assert s['mission_time_s']['mean'] == 110.0 and s['mission_time_s']['n'] == 2
    assert s['conflicts']['max'] == 9
    assert s['task_time_by_robot_s']['forklift_2']['n'] == 1
    assert s['placement_error_cm']['mean'] == 4.0 and s['placement_yaw_deg']['max'] == 3.0
    text = '\n'.join(format_summary(s))
    assert 'successful (all boxes delivered): 2 (67 %)' in text and 'forklift_2' in text


def test_summarize_handles_no_data():
    s = summarize([], [])
    assert s['success_rate'] == 0.0 and s['mission_time_s'] is None
    assert 'no data' in '\n'.join(format_summary(s))


# ------------------------------------------------------------------------------ robot tracker

def test_the_tracker_counts_distance_only_while_the_robot_moves():
    from forklift_test.experiments import RobotTracker
    tr = RobotTracker()
    # 2 s standing with position jitter, then 4 s at 0.5 m/s, then 3 s at a task stop
    for t, x, speed in [(0.0, 0.00, 0.0), (1.0, 0.02, 0.0), (2.0, 0.00, 0.0), (3.0, 0.5, 0.5),
                        (4.0, 1.0, 0.5), (5.0, 1.5, 0.5), (6.0, 2.0, 0.5), (7.0, 2.01, 0.0),
                        (8.0, 2.0, 0.0), (9.0, 2.02, 0.0)]:
        tr.add('forklift_1', t, x, 0.0, speed, 'PICKING')
    s = tr.stats['forklift_1']
    # the segment that starts at speed 0.5 counts as moving (its distance is added)
    assert s['moving_s'] == 4.0 and s['distance_m'] == pytest.approx(1.51, abs=0.001)
    assert s['stopped_s'] == 5.0 and s['idle_s'] == 0.0


def test_the_tracker_counts_idle_time_gaps_and_jumps():
    from forklift_test.experiments import RobotTracker
    tr = RobotTracker()
    tr.add('forklift_2', 0.0, 5.0, 0.0, 0.0, 'IDLE')
    tr.add('forklift_2', 2.0, 5.0, 0.0, 0.0, 'IDLE')            # 2 s idle
    tr.add('forklift_2', 20.0, 5.0, 0.0, 0.5, 'NAVIGATING_TO_PICKUP')   # gap: not counted
    tr.add('forklift_2', 21.0, 5.4, 0.0, 0.5, 'NAVIGATING_TO_PICKUP')   # 0.4 m moving
    tr.add('forklift_2', 22.0, 9.0, 0.0, 0.5, 'NAVIGATING_TO_PICKUP')   # a jump of 3.6 m
    s = tr.stats['forklift_2']
    assert s['idle_s'] == 2.0 and s['moving_s'] == 2.0
    assert s['distance_m'] == pytest.approx(0.4)
    rows = tr.rows(3, 'racks')
    assert rows == [{'run': 3, 'mission': 'racks', 'robot': 'forklift_2', 'distance_m': 0.4,
                     'moving_s': 2.0, 'stopped_s': 0.0, 'idle_s': 2.0}]


def test_summarize_has_the_statistics_of_each_robot():
    robots = [{'run': 1, 'robot': 'forklift_1', 'distance_m': 40.0, 'moving_s': 90.0,
               'stopped_s': 30.0, 'idle_s': 5.0},
              {'run': 2, 'robot': 'forklift_1', 'distance_m': 44.0, 'moving_s': 94.0,
               'stopped_s': 28.0, 'idle_s': 7.0}]
    s = summarize([], [], robots)
    assert s['robots']['forklift_1']['distance_m']['mean'] == 42.0
    text = '\n'.join(format_summary(s))
    assert 'forklift_1 distance per run' in text and 'idle (no task)' in text
