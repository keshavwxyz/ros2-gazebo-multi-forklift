"""Reservations, path conflicts, priority rules, deadlock detection."""

from forklift_fleet.conflicts import (choose_priority, Contender, DeadlockMonitor, in_zone,
                                      path_conflict, ReservationTable, trim_path)


def test_reservation_is_exclusive_renewable_and_expires():
    t = ReservationTable(ttl=10.0)
    assert t.grant('SHELF_01', 'forklift_1', 0.0) == (True, 'forklift_1')
    assert t.grant('SHELF_01', 'forklift_2', 1.0) == (False, 'forklift_1')
    assert t.grant('SHELF_01', 'forklift_1', 8.0)[0]            # renew
    assert t.items['SHELF_01'].stamp == 0.0 and t.items['SHELF_01'].expires == 18.0
    assert t.holder('SHELF_01', 17.0) == 'forklift_1'
    assert t.holder('SHELF_01', 18.5) == ''                       # expired: it does not block now
    assert t.grant('SHELF_01', 'forklift_2', 18.5)[0]
    assert [r.resource for r in t.expire(100.0)] == ['SHELF_01']


def test_release_only_by_owner():
    t = ReservationTable()
    t.grant('PICK_02', 'forklift_1', 0.0)
    assert not t.release('PICK_02', 'forklift_2')
    assert t.release('PICK_02', 'forklift_1') and t.holder('PICK_02', 0.0) == ''
    t.grant('A', 'forklift_1', 0.0)
    t.grant('B', 'forklift_1', 0.0)
    t.release_all('forklift_1')
    assert t.held_by('forklift_1', 0.0) == []


def test_trim_path_starts_near_the_robot_and_stops_at_lookahead():
    path = [(x * 0.5, 0.0) for x in range(20)]
    ahead = trim_path(path, (2.1, 0.0), 2.0)
    assert ahead[0] == (2.0, 0.0) and ahead[-1] == (4.0, 0.0)


def test_head_on_paths_conflict_and_parallel_paths_do_not():
    a_path = [(x * 0.25, 0.0) for x in range(0, 40)]                 # to the east along y=0
    b_path = [(10 - x * 0.25, 0.0) for x in range(0, 40)]           # to the west along y=0
    conflict, d, _ = path_conflict((0, 0), a_path, (6.0, 0), b_path, 1.8, 6.0)
    assert conflict and d < 1.8
    far = [(10 - x * 0.25, 4.0) for x in range(0, 40)]
    assert not path_conflict((0, 0), a_path, (6.0, 4.0), far, 1.8, 6.0)[0]


def test_robot_standing_on_the_path_conflicts():
    a_path = [(x * 0.25, 0.0) for x in range(0, 40)]
    assert path_conflict((0, 0), a_path, (3.0, 0.5), [], 1.8, 6.0)[0]
    # farther than lookahead
    assert not path_conflict((0, 0), a_path, (8.0, 0.5), [], 1.8, 6.0)[0]


def test_priority_rules_in_order():
    loaded = Contender('forklift_2', carrying=True)
    assert choose_priority(Contender('forklift_1', moving=True), loaded)[:2] == (
        'forklift_2', 'forklift_1')
    inside = Contender('forklift_2', inside_own_zone=True)
    assert choose_priority(Contender('forklift_1', moving=True), inside)[2] == \
        'already inside its reserved zone'
    assert choose_priority(Contender('forklift_1'), Contender('forklift_2', moving=True))[0] \
        == 'forklift_2'
    p, y, rule = choose_priority(Contender('forklift_2'), Contender('forklift_1'))
    assert (p, y, rule) == ('forklift_1', 'forklift_2', 'robot-id tie-breaker')


def test_robot_in_the_others_destination_zone_passes_first():
    # Gazebo, head-on: forklift_2 yielded in the home zone of forklift_1. forklift_1 (with or
    # without a load) could not arrive while forklift_2 waited there.
    blocker = Contender('forklift_2', in_others_target=True)
    loaded = Contender('forklift_1', carrying=True, moving=True)
    assert choose_priority(loaded, blocker) == (
        'forklift_2', 'forklift_1', "must clear the other robot's destination zone")


def test_priority_is_symmetric_no_ping_pong():
    a, b = Contender('forklift_1', moving=True), Contender('forklift_2', moving=True)
    assert choose_priority(a, b)[:2] == choose_priority(b, a)[:2]


def test_deadlock_needs_long_wait_and_no_progress():
    m = DeadlockMonitor(timeout=40.0, window=15.0, min_progress=0.3)
    m.start(0.0)
    for t in range(0, 60):
        m.update(float(t), (0.0, 0.0))
        if t < 40:
            assert not m.deadlocked(float(t))
    assert m.deadlocked(59.0)
    m2 = DeadlockMonitor(timeout=40.0, window=15.0, min_progress=0.3)
    m2.start(0.0)
    for t in range(0, 60):
        m2.update(float(t), (t * 0.1, 0.0))              # the priority robot moves
    assert not m2.deadlocked(59.0)


def test_in_zone():
    assert in_zone((1.0, 1.0), (0.0, 0.0, 1.5)) and not in_zone((2.0, 2.0), (0.0, 0.0, 1.5))


# ------------------------------------------------------------- strict order and memory (arbiter)

def test_a_robot_that_works_at_its_place_has_the_priority_over_a_robot_that_passes():
    from forklift_fleet.conflicts import choose_priority, Contender
    working = Contender('forklift_2', manipulating=True)
    passing = Contender('forklift_1', moving=True, in_others_target=True)
    pr, yl, rule = choose_priority(working, passing)
    assert (pr, yl) == ('forklift_2', 'forklift_1') and 'cannot move' in rule


def test_the_robot_that_reserved_the_zone_first_goes_before_a_newcomer():
    from forklift_fleet.conflicts import choose_priority, Contender
    pr, yl, rule = choose_priority(Contender('forklift_2', holds_target=True),
                                   Contender('forklift_1'))
    assert (pr, yl, rule) == ('forklift_2', 'forklift_1', 'reserved the zone first')


def test_the_priority_is_a_strict_order_without_cycles():
    """
    Check that a chain of robots has no cycle (no cyclic wait).

    A robot that beats a second robot never loses to a robot that loses to the second robot.
    """
    import itertools
    import random
    from forklift_fleet.conflicts import choose_priority, Contender
    rng = random.Random(7)
    for _ in range(300):
        group = [Contender(f'r{i}', *(rng.random() < 0.4 for _ in range(7)))
                 for i in range(4)]
        beats = {(a.robot_id, b.robot_id)
                 for a, b in itertools.permutations(group, 2)
                 if choose_priority(a, b)[0] == a.robot_id}
        for a, b in itertools.permutations(group, 2):
            assert ((a.robot_id, b.robot_id) in beats) != ((b.robot_id, a.robot_id) in beats)
        for a, b, c in itertools.permutations([g.robot_id for g in group], 3):
            if (a, b) in beats and (b, c) in beats:
                assert (a, c) in beats, f'cycle {a} > {b} > {c}'


def test_the_arbiter_keeps_its_decision_while_the_robots_meet():
    from forklift_fleet.conflicts import Contender, PairArbiter
    arbiter = PairArbiter(hold=8.0)
    first = arbiter.decide(Contender('forklift_1', moving=True), Contender('forklift_2'), 0.0)
    assert first[:2] == ('forklift_1', 'forklift_2')
    # the facts flip (the other robot moves, the first robot stopped), the decision does not
    for t in (1.0, 3.0, 6.0, 9.0, 12.0):
        again = arbiter.decide(Contender('forklift_1'), Contender('forklift_2', moving=True,
                                                                  manipulating=True), t)
        assert again[:2] == ('forklift_1', 'forklift_2'), f'changed at {t} s'


def test_the_arbiter_decides_again_after_the_robots_were_apart_for_the_hold_time():
    from forklift_fleet.conflicts import Contender, PairArbiter
    arbiter = PairArbiter(hold=8.0)
    arbiter.decide(Contender('forklift_1', moving=True), Contender('forklift_2'), 0.0)
    pr, yl, _ = arbiter.decide(Contender('forklift_1'), Contender('forklift_2', moving=True),
                               20.0)
    assert (pr, yl) == ('forklift_2', 'forklift_1')
    arbiter.expire(40.0)
    assert not arbiter.decisions


def test_a_person_always_wins_and_override_records_a_swap():
    from forklift_fleet.conflicts import Contender, PairArbiter
    arbiter = PairArbiter()
    arbiter.decide(Contender('forklift_1', manipulating=True), Contender('forklift_2'), 0.0)
    pr, yl, rule = arbiter.decide(Contender('forklift_1', manipulating=True),
                                  Contender('human_1', human=True), 1.0)
    assert (pr, yl) == ('human_1', 'forklift_1') and 'person' in rule
    arbiter.override('forklift_2', 'forklift_1', 'deadlock swap', 2.0)
    assert arbiter.decide(Contender('forklift_1', manipulating=True), Contender('forklift_2'),
                          3.0)[:2] == ('forklift_2', 'forklift_1')


# ------------------------------------------------------------------ one zone for one position

def test_places_at_the_same_position_are_one_zone():
    from forklift_fleet.conflicts import build_zones
    places = {'PICK_RACK_W_LOW': ((-5.2, 2.72), (-5.2, 5.3)),
              'PICK_RACK_W_HIGH': ((-5.2, 2.72), (-5.2, 5.3)),
              'RACK_W_LOW': ((-5.2, 2.72), (-5.2, 5.3)),
              'SHELF_01': ((-3.0, 2.72), (-3.0, 5.3)),
              'RACK_E_LOW': ((5.2, 2.72), (5.2, 5.3))}
    zones, alias = build_zones(places, 2.0)
    assert alias['PICK_RACK_W_HIGH'] == alias['RACK_W_LOW'] == 'PICK_RACK_W_LOW'
    assert alias['SHELF_01'] == 'SHELF_01' and alias['RACK_E_LOW'] == 'RACK_E_LOW'
    assert zones['RACK_W_LOW'] == zones['PICK_RACK_W_LOW'] == (-5.2, 4.01, 2.0)
    assert set(zones) == set(places)


def test_the_real_mission_has_one_zone_for_the_decks_of_a_rack():
    from forklift_task_manager.mission_config import default_mission_path, load_mission
    from forklift_fleet.conflicts import build_zones
    m = load_mission(default_mission_path())
    places = {pid: ((m.staging_pose(p).x, m.staging_pose(p).y), (p.x, p.y))
              for pid, p in m.pickups.items()}
    places.update({did: ((m.staging_pose(d.pose).x, m.staging_pose(d.pose).y),
                         (d.pose.x, d.pose.y)) for did, d in m.destinations.items()})
    _, alias = build_zones(places, 2.0)
    for side in ('W', 'E'):
        ids = {alias[f'{pre}{side}_{lvl}'] for pre in ('PICK_RACK_', 'RACK_')
               for lvl in ('LOW', 'HIGH')}
        assert len(ids) == 1, ids
    assert len({alias[p] for p in ('PICK_01', 'PICK_02', 'PICK_03', 'SHELF_01', 'SHELF_02',
                                   'SHELF_03')}) == 6          # the floor places stay apart


def test_a_task_needs_both_places_before_the_pickup_and_the_destination_after_it():
    from forklift_fleet.conflicts import task_zones
    assert task_zones('PICK_RACK_W_LOW', 'SHELF_01', False) == {'PICK_RACK_W_LOW', 'SHELF_01'}
    assert task_zones('PICK_RACK_W_LOW', 'SHELF_01', True) == {'SHELF_01'}


def test_peek_returns_the_stored_decision_without_deciding():
    from forklift_fleet.conflicts import Contender, PairArbiter
    arbiter = PairArbiter(hold=8.0)
    assert arbiter.peek('forklift_1', 'forklift_2', 0.0) is None
    arbiter.decide(Contender('forklift_1'), Contender('forklift_2', moving=True), 0.0)
    assert arbiter.peek('forklift_2', 'forklift_1', 5.0)[:2] == ('forklift_2', 'forklift_1')
    assert arbiter.peek('forklift_1', 'forklift_2', 20.0) is None            # too old


# ------------------------------------------------------------------------------ reroute helpers

def test_a_zone_becomes_a_filled_disc_of_points_that_leaves_no_gap_for_a_robot():
    import math
    from forklift_fleet.conflicts import disc_points
    zone = (-3.0, 4.0, 2.0)
    pts = disc_points(zone, 0.2)
    assert all(math.hypot(x - zone[0], y - zone[1]) <= 2.0 + 1e-9 for x, y in pts)
    assert (-3.0, 4.0) in [(round(x, 6), round(y, 6)) for x, y in pts]
    assert math.pi * 2.0 ** 2 / 0.04 * 0.9 < len(pts) < math.pi * 2.0 ** 2 / 0.04 * 1.1
    assert disc_points((0.0, 0.0, 0.0), 0.2) == [(0.0, 0.0)]


def test_path_enters_zone_uses_the_margin():
    from forklift_fleet.conflicts import path_enters_zone
    zone = (0.0, 0.0, 2.0)
    assert path_enters_zone([(5.0, 0.0), (2.5, 0.0)], zone, margin=0.6)
    assert not path_enters_zone([(5.0, 0.0), (2.5, 0.0)], zone)
    assert not path_enters_zone([], zone)


def test_the_reroute_verdict():
    from forklift_fleet.conflicts import reroute_verdict
    zone = (0.0, 0.0, 2.0)
    crossing, around = [(4.0, 0.0), (0.0, 0.0)], [(4.0, 3.0), (0.0, 3.5), (-4.0, 3.0)]
    assert reroute_verdict(10.0, 9.0, 6.0, crossing, zone, True) == 'pending'
    assert reroute_verdict(10.0, 9.0, 6.0, [], zone, True) == 'pending'
    assert reroute_verdict(10.0, 9.0, 6.0, around, zone, True) == 'rerouted'
    assert reroute_verdict(16.0, 9.0, 6.0, crossing, zone, True) == 'give_up'     # timeout
    assert reroute_verdict(16.0, 9.0, 6.0, [], zone, True) == 'give_up'
    assert reroute_verdict(10.0, 9.0, 6.0, around, zone, False) == 'give_up'      # no navigation
    # a plan that passes 0.2 m outside the circle is too close (margin 0.3 m)
    assert reroute_verdict(10.0, 9.0, 6.0, [(2.2, 0.0)], zone, True) == 'pending'


def test_a_robot_that_comes_too_near_stops_looking_for_a_route():
    from forklift_fleet.conflicts import reroute_verdict
    zone, crossing = (0.0, 0.0, 2.0), [(4.0, 0.0), (0.0, 0.0)]
    # the plan still enters the zone, the robot is 2.5 m from the edge: it may look on
    assert reroute_verdict(10.0, 9.0, 6.0, crossing, zone, True, 0.3, 2.5, 2.2) == 'pending'
    # 2.0 m from the edge (the forks are 1.4 m long): it must wait now
    assert reroute_verdict(10.0, 9.0, 6.0, crossing, zone, True, 0.3, 2.0, 2.2) == 'give_up'
    # a plan around the zone is accepted at any distance
    around = [(4.0, 3.0), (0.0, 3.5)]
    assert reroute_verdict(10.0, 9.0, 6.0, around, zone, True, 0.3, 0.5, 2.2) == 'rerouted'


# ------------------------------------------------------- the deadlock depends on the cause

def test_a_robot_that_waits_out_of_the_way_is_never_a_deadlock():
    m = DeadlockMonitor(timeout=5.0, window=4.0, min_progress=0.2)
    m.start(0.0)
    for t in range(0, 120):                       # two minutes: the priority robot stands still
        m.update(float(t), (0.0, 0.0), blocking=False)
        assert not m.deadlocked(float(t))


def test_a_robot_in_the_way_of_a_robot_that_cannot_move_is_a_deadlock_after_a_few_seconds():
    m = DeadlockMonitor(timeout=5.0, window=4.0, min_progress=0.2)
    m.start(0.0)
    found = None
    for t in range(0, 30):
        m.update(float(t), (1.0, 1.0), blocking=True)
        if m.deadlocked(float(t)):
            found = t
            break
    assert found is not None and 5 <= found <= 7, found


def test_the_count_restarts_when_the_robot_leaves_the_way_and_after_a_recovery_step():
    m = DeadlockMonitor(timeout=5.0, window=4.0, min_progress=0.2)
    m.start(0.0)
    for t in range(0, 4):
        m.update(float(t), (0.0, 0.0), blocking=True)
    m.update(4.0, (0.0, 0.0), blocking=False)       # it moved out of the way: the count is gone
    for t in range(5, 9):
        m.update(float(t), (0.0, 0.0), blocking=True)
    assert not m.deadlocked(8.0)                    # blocking for 3 s only
    m.update(9.0, (0.0, 0.0), blocking=True)
    m.update(10.0, (0.0, 0.0), blocking=True)
    assert m.deadlocked(10.0)
    m.start(10.0)                                   # a recovery step (back up): count again
    assert not m.deadlocked(10.5)


def test_a_priority_robot_that_moves_is_not_a_deadlock_even_if_the_other_robot_is_in_the_way():
    m = DeadlockMonitor(timeout=5.0, window=4.0, min_progress=0.2)
    m.start(0.0)
    for t in range(0, 30):
        m.update(float(t), (0.5 * t, 0.0), blocking=True)
        assert not m.deadlocked(float(t))
