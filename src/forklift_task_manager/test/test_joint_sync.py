"""Tests of the synchronisation points of a joint load (no ROS)."""

from forklift_task_manager.joint_sync import (
    ABORT_KEEP, FRESH, LINGER, PROGRESS_FRESH, PROGRESS_KEEP, SyncBoard)


def test_not_ready_until_the_partner_arrives():
    board = SyncBoard()
    assert not board.ready(['B2'], 'staged', 10.0)
    board.hear('ARRIVED', 'B2', 'staged', 10.0)
    assert board.ready(['B2'], 'staged', 10.5)
    assert not board.ready(['B2'], 'aligned', 10.5)      # another point


def test_an_old_arrival_does_not_count():
    board = SyncBoard()
    board.hear('ARRIVED', 'B2', 'staged', 10.0)
    assert board.ready(['B2'], 'staged', 10.0 + FRESH)
    assert not board.ready(['B2'], 'staged', 10.0 + FRESH + 0.1)


def test_all_partners_are_needed():
    board = SyncBoard()
    board.hear('ARRIVED', 'B2', 'p', 1.0)
    assert not board.ready(['B2', 'B3'], 'p', 1.0)
    board.hear('ARRIVED', 'B3', 'p', 1.0)
    assert board.ready(['B2', 'B3'], 'p', 1.0)


def test_abort_of_a_partner():
    board = SyncBoard()
    assert board.aborted(['B2'], 5.0) == ''
    board.hear('ABORT', 'B2', 'pickup ALIGNMENT_FAILED', 5.0)
    assert 'B2' in board.aborted(['B2'], 6.0)
    assert board.aborted(['B3'], 6.0) == ''
    assert board.aborted(['B2'], 5.0 + ABORT_KEEP + 1.0) == ''


def test_messages_repeat_while_waiting_and_for_a_while_after_passing():
    board = SyncBoard()
    board.arrive('B1', 'staged')
    assert board.messages(100.0) == ['ARRIVED|B1|staged']
    assert board.messages(500.0) == ['ARRIVED|B1|staged']      # no end while it waits
    board.passed('B1', 'staged', 500.0)
    assert board.messages(500.0 + LINGER - 0.1) == ['ARRIVED|B1|staged']
    assert board.messages(500.0 + LINGER + 0.1) == []
    assert board.waiting == {}


def test_lead_is_how_far_ahead_of_the_partner():
    board = SyncBoard()
    board.hear('PROGRESS', 'B2', 'back_out|0.50', 10.0)
    assert abs(board.lead(['B2'], 'back_out', 0.40, 10.1) - 0.10) < 1e-9
    assert abs(board.lead(['B2'], 'back_out', 0.60, 10.1) + 0.10) < 1e-9


def test_lead_is_none_when_a_partner_is_silent():
    board = SyncBoard()
    assert board.lead(['B2'], 'insert', 0.5, 1.0) is None
    board.hear('PROGRESS', 'B2', 'insert|0.5', 1.0)
    assert board.lead(['B2'], 'insert', 0.5, 1.0 + PROGRESS_FRESH + 0.1) is None
    assert board.lead([], 'insert', 0.5, 1.0) == 0.0


def test_lead_is_the_largest_over_the_partners():
    board = SyncBoard()
    board.hear('PROGRESS', 'B2', 'p|0.3', 1.0)
    board.hear('PROGRESS', 'B3', 'p|0.6', 1.0)
    assert abs(board.lead(['B2', 'B3'], 'p', 0.2, 1.0) - 0.4) < 1e-9


def test_begin_forgets_old_reports_and_finish_repeats_zero_for_a_while():
    board = SyncBoard()
    board.hear('PROGRESS', 'B2', 'insert|0.0', 1.0)
    board.begin('B1', 'insert')
    assert board.lead(['B2'], 'insert', 0.5, 1.1) is None
    board.finish('B1', 'insert', 2.0)
    assert 'PROGRESS|B1|insert|0.0' in board.messages(2.5)
    assert 'PROGRESS|B1|insert|0.0' not in board.messages(2.0 + PROGRESS_KEEP + 1.0)


def test_abort_carries_the_time_when_the_part_failed():
    board = SyncBoard()
    board.hear('ABORT', 'B2', '10.000 pickup ALIGNMENT_FAILED', 41.0)        # a late repeat
    assert board.aborts['B2'] == (10.0, 'pickup ALIGNMENT_FAILED')
    assert board.aborted(['B2'], 41.0) == '', 'it failed more than ABORT_KEEP ago'
    board.hear('ABORT', 'B2', '39.500 pickup ALIGNMENT_FAILED', 41.0)
    assert 'ALIGNMENT_FAILED' in board.aborted(['B2'], 41.0)


def test_a_new_try_ignores_the_failures_of_before_but_not_new_ones():
    board = SyncBoard()
    board.hear('ABORT', 'B2', '10.000 pickup ALIGNMENT_FAILED', 10.2)
    board.restart('B1', 12.0)
    board.hear('ABORT', 'B2', '10.000 pickup ALIGNMENT_FAILED', 12.2)         # a repeat
    assert board.aborted(['B2'], 12.3) == ''
    board.hear('ABORT', 'B2', '13.000 pickup ALIGNMENT_FAILED', 13.1)         # it fails again
    assert board.aborted(['B2'], 13.2) != ''


def test_a_new_try_stops_this_robot_from_saying_that_it_failed():
    board = SyncBoard()
    board.abort('B1', 'pickup X', 5.0)
    board.restart('B1', 6.0)
    assert 'B1' not in board.aborts


def test_a_partner_at_a_later_point_has_passed_this_one():
    board = SyncBoard()
    board.hear('ARRIVED', 'B2', 'aligned', 10.0)
    assert board.ready(['B2'], 'staged', 10.5), 'the partner waits at aligned: it passed staged'
    assert board.ready(['B2'], 'aligned', 10.5)
    assert not board.ready(['B2'], 'inserted', 10.5), 'but it has not reached the next point'
    assert not board.ready(['B2'], 'staged', 10.0 + FRESH + 0.1), 'and the message must be fresh'


def test_points_that_are_not_in_the_sequence_need_an_exact_match():
    board = SyncBoard()
    board.hear('ARRIVED', 'B2', 'carry_ready', 10.0)
    assert not board.ready(['B2'], 'leader_staged', 10.5)


def test_a_verified_part_is_known_while_it_is_repeated_and_not_after_a_restart():
    b = SyncBoard()
    b.hear('ARRIVED', 'BOX_M2', 'verified', 10.0)
    assert b.ready(['BOX_M2'], 'verified', 10.5)
    assert not b.ready(['BOX_M2'], 'verified', 12.0)       # not repeated any more
    b.arrive('BOX_M1', 'verified')
    b.passed('BOX_M1', 'verified', 100.0)
    assert any('verified' in m for m in b.messages(50.0))
    b.restart('BOX_M1', 60.0)
    assert not any('verified' in m for m in b.messages(61.0))
