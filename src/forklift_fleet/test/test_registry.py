"""Task registry: lifecycle, ownership, duplicate claims, release and hold policy."""

from forklift_fleet.registry import (ASSIGNED, AVAILABLE, DELIVERED, FAILED, HELD,
                                     PENDING, PICKED_UP, PICKUP_IN_PROGRESS, RESERVED,
                                     TaskRegistry, TransitionError)
import pytest

BOXES = [('BOX_A', 'PICK_01', 'SHELF_01'), ('BOX_B', 'PICK_02', 'SHELF_03'),
         ('BOX_C', 'PICK_03', 'SHELF_02')]


def reg():
    return TaskRegistry(BOXES, max_attempts=2)


def test_initial_state_and_order():
    r = reg()
    assert [t.box_id for t in r.unassigned()] == ['BOX_A', 'BOX_B', 'BOX_C']
    assert all(t.state == AVAILABLE and not t.owner for t in r.tasks.values())


def test_duplicate_claims_get_exactly_one_grant():
    r = reg()
    results = [r.claim('BOX_A', 'forklift_1'), r.claim('BOX_A', 'forklift_2')]
    assert [g for g, _, _ in results] == [True, False]
    assert 'already owned by forklift_1' in results[1][2]
    assert r.by_box('BOX_A').owner == 'forklift_1'


def test_robot_cannot_own_two_tasks():
    r = reg()
    assert r.claim('BOX_A', 'forklift_1')[0]
    granted, _, reason = r.claim('BOX_B', 'forklift_1')
    assert not granted and 'already owns task_BOX_A' in reason


def test_reservation_blocks_other_robots_but_not_the_planned_one():
    r = reg()
    r.reserve('task_BOX_B', 'forklift_2')
    assert r.by_box('BOX_B').state == RESERVED
    assert not r.claim('BOX_B', 'forklift_1')[0]
    granted, t, _ = r.claim('BOX_B', 'forklift_2')
    assert granted and t.state == ASSIGNED and t.reserved_for == ''


def test_assignment_ids_are_unique():
    r = reg()
    _, t, _ = r.claim('BOX_A', 'forklift_1')
    first = t.assignment_id
    r.release('task_BOX_A', 'forklift_1', 'nav failed')
    _, t, _ = r.claim('BOX_A', 'forklift_2')
    assert t.assignment_id != first


def test_only_the_owner_reports_progress_and_the_chain_is_validated():
    r = reg()
    r.claim('BOX_A', 'forklift_1')
    with pytest.raises(TransitionError):
        r.advance('task_BOX_A', PICKUP_IN_PROGRESS, 'forklift_2')
    r.advance('task_BOX_A', PICKED_UP, 'forklift_1')        # late report: goes through the chain
    states = [new for _, _, _, new, _, _ in r.log]
    assert states[-2:] == [PICKUP_IN_PROGRESS, PICKED_UP]
    r.advance('task_BOX_A', DELIVERED, 'forklift_1')
    t = r.by_box('BOX_A')
    assert t.state == DELIVERED and 'placement verified' in t.last_confirmed
    with pytest.raises(TransitionError):
        # after DELIVERED, no transition is possible
        r.advance('task_BOX_A', PICKED_UP, 'forklift_1')


def test_release_before_lifting_makes_it_available_then_failed():
    r = reg()
    r.claim('BOX_C', 'forklift_2')
    r.release('task_BOX_C', 'forklift_2', 'box not visible')
    t = r.by_box('BOX_C')
    assert t.state == AVAILABLE and t.attempts == 1 and t.owner == ''
    r.claim('BOX_C', 'forklift_1')
    r.release('task_BOX_C', 'forklift_1', 'box not visible')
    assert r.by_box('BOX_C').state == FAILED


def test_load_on_forks_cannot_be_released_only_held():
    r = reg()
    r.claim('BOX_A', 'forklift_1')
    r.advance('task_BOX_A', PICKED_UP, 'forklift_1')
    with pytest.raises(TransitionError):
        r.release('task_BOX_A', 'forklift_1', 'robot lost')
    r.hold('task_BOX_A', 'forklift_1 unavailable while carrying')
    t = r.by_box('BOX_A')
    assert t.state == HELD and not r.claim('BOX_A', 'forklift_2')[0]
    r.operator_release('task_BOX_A', 'operator put the box back', box_at_pickup=True)
    assert r.by_box('BOX_A').state == AVAILABLE


def test_finished_and_all_delivered():
    r = reg()
    for box, robot in (('BOX_A', 'forklift_1'), ('BOX_B', 'forklift_2')):
        r.claim(box, robot)
        r.advance(f'task_{box}', DELIVERED, robot)
    assert not r.finished()
    r.claim('BOX_C', 'forklift_1')
    r.advance('task_BOX_C', DELIVERED, 'forklift_1')
    assert r.finished() and r.all_delivered()


def test_unknown_box_claim_is_refused():
    granted, t, reason = reg().claim('BOX_Z', 'forklift_1')
    assert not granted and t is None and 'unknown' in reason


# ---------------------------------------------------------------- handover (two legs)

HANDOVER = [('BOX_R', 'PICK_A1_HIGH', 'TRANSFER_1', 1, 2),
            ('BOX_R', 'TRANSFER_1', 'OUT_1', 2, 2),
            ('BOX_S', 'PICK_A2_HIGH', 'TRANSFER_2', 1, 2),
            ('BOX_S', 'TRANSFER_2', 'OUT_2', 2, 2)]


def handover():
    return TaskRegistry(HANDOVER, max_attempts=2)


def test_a_box_with_two_legs_has_one_task_for_each_leg():
    r = handover()
    assert [t.task_id for t in r.legs_of('BOX_R')] == ['task_BOX_R_L1', 'task_BOX_R_L2']
    first, second = r.legs_of('BOX_R')
    assert (first.leg, first.final, first.successor) == (1, False, 'task_BOX_R_L2')
    assert (second.leg, second.final, second.predecessor) == (2, True, 'task_BOX_R_L1')


def test_the_second_leg_waits_until_the_load_is_at_the_station():
    r = handover()
    assert r.tasks['task_BOX_R_L2'].state == PENDING
    assert [t.task_id for t in r.unassigned()] == ['task_BOX_R_L1', 'task_BOX_S_L1']
    granted, _, reason = r.claim('BOX_R', 'forklift_2')         # by_box gives the first leg
    assert granted and r.tasks['task_BOX_R_L1'].owner == 'forklift_2'
    r.tasks['task_BOX_R_L1'].state = DELIVERED                  # without the unlock
    granted, _, reason = r.claim('BOX_R', 'forklift_1')
    assert not granted and 'waits for task_BOX_R_L1' in reason


def test_a_delivered_first_leg_releases_the_second_one():
    r = handover()
    r.claim('BOX_R', 'forklift_1')
    r.advance('task_BOX_R_L1', DELIVERED, 'forklift_1', 'placed at the station')
    second = r.tasks['task_BOX_R_L2']
    assert second.state == AVAILABLE and 'handover' in second.last_confirmed
    assert not r.box_delivered('BOX_R') and not r.finished()
    granted, t, _ = r.claim('BOX_R', 'forklift_2')
    assert granted and t.task_id == 'task_BOX_R_L2'
    r.advance(t.task_id, DELIVERED, 'forklift_2', 'placed at the ramp')
    assert r.box_delivered('BOX_R') and r.delivered_boxes() == ['BOX_R']


def test_a_failed_first_leg_fails_the_second_one():
    r = handover()
    r.claim('BOX_R', 'forklift_1')
    for _ in range(2):                              # max_attempts: the second one fails the task
        r.release('task_BOX_R_L1', 'forklift_1', 'BOX_NOT_VISIBLE')
        if r.tasks['task_BOX_R_L1'].state == AVAILABLE:
            r.claim('BOX_R', 'forklift_1')
    assert r.tasks['task_BOX_R_L1'].state == FAILED
    assert r.tasks['task_BOX_R_L2'].state == FAILED
    assert 'task_BOX_R_L1 failed' in r.tasks['task_BOX_R_L2'].failure_reason
    assert not r.box_delivered('BOX_R') and not r.all_delivered()


def test_a_held_first_leg_holds_the_second_one():
    r = handover()
    r.claim('BOX_S', 'forklift_1')
    r.advance('task_BOX_S_L1', PICKED_UP, 'forklift_1')
    r.hold('task_BOX_S_L1', 'robot lost with the load on its forks')
    assert r.tasks['task_BOX_S_L2'].state == HELD
    assert r.station_of('BOX_S') == 'TRANSFER_2' and r.station_of('BOX_R') == 'TRANSFER_1'


def test_a_retry_of_the_first_leg_keeps_the_second_one_waiting():
    r = handover()
    r.claim('BOX_R', 'forklift_1')
    r.release('task_BOX_R_L1', 'forklift_1', 'navigation failed')
    assert r.tasks['task_BOX_R_L1'].state == AVAILABLE
    assert r.tasks['task_BOX_R_L2'].state == PENDING
