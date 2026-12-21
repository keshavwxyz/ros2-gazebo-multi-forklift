"""Tests of the person detection in a LiDAR scan (no ROS)."""

import math

from forklift_fleet.humans import (carried_load_circles, detect_humans, HumanTracker,
                                   load_circles, predicted_way, scan_points)
from forklift_fleet.pullover import ClearanceMap
import numpy as np


def hall():
    """Return a free hall of 20 x 20 m (origin -10, -10) with walls at the border."""
    img = np.full((400, 400), 254, dtype=np.uint8)
    img[:6, :] = img[-6:, :] = img[:, :6] = img[:, -6:] = 0
    return ClearanceMap.from_image(img, 0.05, (-10.0, -10.0))


def scan(pose, circles=(), boxes=(), n=381, fov=math.radians(190)):
    """Ranges of a scan in a hall with round obstacles (x, y, r) and square ones (x, y, half)."""
    x, y, yaw = pose
    a0 = -fov / 2
    inc = fov / (n - 1)
    ranges = []
    for i in range(n):
        a = yaw + a0 + i * inc
        dx, dy = math.cos(a), math.sin(a)
        best = 10.0
        for cx, cy, r in circles:
            fx, fy = x - cx, y - cy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - r * r)
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if 0 < t < best:
                    best = t
        for cx, cy, h in boxes:
            for t in [i / 1000 * 10 for i in range(1, 1000)]:
                px, py = x + t * dx, y + t * dy
                if abs(px - cx) <= h and abs(py - cy) <= h:
                    best = min(best, t)
                    break
        ranges.append(best if best < 10.0 else float('inf'))
    return ranges, a0, inc


def run(pose, **kw):
    ranges, a0, inc = scan(pose, **{k: v for k, v in kw.items() if k in ('circles', 'boxes')})
    pts = scan_points(ranges, a0, inc, pose)
    return detect_humans(pts, hall(), kw.get('exclude', ()))


def test_a_person_in_the_hall_is_found_at_the_right_place():
    found = run((0.0, 0.0, 0.0), circles=[(3.0, 0.5, 0.2)])
    assert len(found) == 1
    assert math.dist(found[0], (3.0, 0.5)) < 0.25


def test_two_people_are_two_detections():
    found = run((0.0, 0.0, 0.0), circles=[(3.0, 1.5, 0.2), (3.5, -1.5, 0.2)])
    assert len(found) == 2


def test_walls_are_not_people():
    assert run((0.0, 0.0, 0.0)) == []


def test_a_person_at_a_wall_is_not_found():
    # the body is 0.35 m from the wall (x = 9.7): the points count as wall (limit of the detector)
    assert run((5.0, 0.0, 0.0), circles=[(9.55, 0.0, 0.2)]) == []


def test_a_pallet_is_wider_than_a_person():
    assert run((0.0, 0.0, 0.0), boxes=[(3.0, 0.0, 0.4)]) == []


def test_a_robot_that_the_fleet_knows_is_not_a_person():
    assert run((0.0, 0.0, 0.0), circles=[(3.0, 0.0, 0.3)], exclude=[(3.0, 0.0, 1.0)]) == []


def test_the_tracker_keeps_a_person_for_a_moment_and_merges_detections():
    t = HumanTracker(timeout=1.5, merge=0.8, min_hits=3)
    t.update(0.0, [(1.0, 1.0)])
    t.update(0.2, [(1.1, 1.0)])
    t.update(0.4, [(1.3, 1.1)])               # the same person moved
    assert len(t.positions(0.4)) == 1
    assert len(t.positions(1.8)) == 1         # seen 1.4 s ago
    assert t.positions(2.1) == []             # gone


def test_a_ghost_of_one_scan_is_not_a_person():
    t = HumanTracker(timeout=1.5, merge=0.8, min_hits=3)
    t.update(0.0, [(5.0, 5.0)])
    t.update(0.2, [])
    t.update(0.4, [(5.0, 5.1)])               # two hits only
    assert t.positions(0.4) == []


def test_the_tracker_estimates_the_velocity_and_predicts_the_way():
    t = HumanTracker(timeout=1.5, merge=0.8, min_hits=3)
    for i in range(30):                       # a person walks 0.6 m/s along x, 5 detections/s
        t.update(0.2 * i, [(0.12 * i, 1.5)])
    (p, v), = t.tracks(0.2 * 29)
    assert abs(v[0] - 0.6) < 0.1 and abs(v[1]) < 0.05
    way = predicted_way(p, v, horizon=6.0)
    assert way[0] == p and way[-1][0] > p[0] + 3.0 and abs(way[-1][1] - 1.5) < 0.2


def test_a_person_who_stands_has_no_way():
    t = HumanTracker()
    for i in range(10):
        t.update(0.2 * i, [(2.0, 2.0)])
    (p, v), = t.tracks(1.8)
    assert predicted_way(p, v) == []


def test_the_trail_keeps_where_a_person_walked_and_forgets_it_later():
    t = HumanTracker()
    for i in range(30):
        t.update(0.2 * i, [(0.12 * i, 1.5)])
    trail = t.trail(6.0)
    assert len(trail) >= 6 and min(p[0] for p in trail) < 0.5 and max(p[0] for p in trail) > 3.0
    assert t.trail(500.0) == []


def test_short_trail_query_does_not_forget_the_long_trail():
    tracker = HumanTracker()
    for i in range(4):
        tracker.update(float(i) * 0.2, [(1.0, 1.0)])
    assert tracker.trail(30.0, 20.0) == []
    assert len(tracker.trail(30.0, 90.0)) == 1      # a query with a short memory keeps the trail


def test_load_circles_cover_a_wide_load():
    # a load 2.4 m wide (parts 1.2 m apart) at yaw +90 deg stands along the world x axis
    circles = load_circles(0.0, -4.6, math.pi / 2, 1.2)
    xs = sorted(round(c[0], 2) for c in circles)
    assert xs[0] <= -1.2 and xs[-1] >= 1.2
    assert all(abs(c[1] + 4.6) < 1e-6 for c in circles)
    # every point of the face of the load (x from -1.2 to 1.2, 0.3 m in front) is covered
    for i in range(25):
        p = (-1.2 + 0.1 * i, -4.3)
        assert any(math.dist(p, (c[0], c[1])) <= c[2] for c in circles)


def test_carried_load_circles_cover_the_area_in_front_of_the_forks():
    circles = carried_load_circles((1.0, 2.0, math.pi / 2))      # facing north
    # a point 1 m ahead (y = 3) and 1.5 m aside (x = -0.5 or 2.5) is covered
    for p in ((1.0, 3.0), (-0.5, 3.0), (2.5, 3.0), (0.4, 3.7)):
        assert any(math.dist(p, (c[0], c[1])) <= c[2] for c in circles)
    # a point behind the robot is not
    assert not any(math.dist((1.0, 1.0), (c[0], c[1])) <= c[2] for c in circles)


def stood(tracker, at, until=2.0):
    for i in range(int(until / 0.2)):
        tracker.update(0.2 * i, [at])
    return 0.2 * (int(until / 0.2) - 1)


def test_a_person_who_stood_is_remembered_after_the_robots_lose_sight():
    t = HumanTracker(stand_memory=15.0)
    last = stood(t, (2.0, 2.0))
    t.update(last + 5.0, [])                       # nobody reports them for 5 s
    assert t.positions(last + 5.0) == [(2.0, 2.0)]
    (p, v), = t.tracks(last + 5.0)
    assert v == (0.0, 0.0)
    assert t.positions(last + 20.0) == []          # the memory ends


def test_memory_is_off_by_default_and_for_a_person_who_walked():
    t = HumanTracker()
    last = stood(t, (2.0, 2.0))
    t.update(last + 5.0, [])
    assert t.positions(last + 5.0) == []
    w = HumanTracker(stand_memory=15.0)
    for i in range(30):                            # walks 0.6 m/s
        w.update(0.2 * i, [(0.12 * i, 1.5)])
    w.update(0.2 * 29 + 5.0, [])
    assert w.positions(0.2 * 29 + 5.0) == []


def test_a_robot_that_looks_at_the_place_and_sees_nobody_ends_the_memory():
    t = HumanTracker(stand_memory=15.0)
    last = stood(t, (2.0, 2.0))
    t.update(last + 3.0, [])
    t.see((-1.0, 2.0, math.pi), [])                # looks away: the person stays
    assert t.positions(last + 3.0) == [(2.0, 2.0)]
    t.see((6.0, 2.0, math.pi), [])                 # 4 m away, facing the place, in range
    assert t.positions(last + 3.0) == []


def test_a_robot_that_sees_the_person_there_keeps_the_memory_and_a_near_robot_does_not_decide():
    t = HumanTracker(stand_memory=15.0)
    last = stood(t, (2.0, 2.0))
    t.update(last + 3.0, [])
    t.see((5.0, 2.0, math.pi), [(2.1, 2.0)])       # facing it, and the person is detected
    assert len(t.positions(last + 3.0)) == 1
    t.see((2.5, 2.0, math.pi), [])                 # 0.5 m: closer than the detector can judge
    assert len(t.positions(last + 3.0)) == 1


def test_a_new_detection_replaces_the_memory():
    t = HumanTracker(stand_memory=15.0)
    last = stood(t, (2.0, 2.0))
    t.update(last + 3.0, [(2.1, 2.0)])
    assert t.remembered == []


def test_positions_can_leave_out_the_remembered_people():
    t = HumanTracker(stand_memory=15.0)
    last = stood(t, (2.0, 2.0))
    t.update(last + 3.0, [])
    assert t.positions(last + 3.0) == [(2.0, 2.0)]
    assert t.positions(last + 3.0, remembered=False) == []
    assert t.tracks(last + 3.0, remembered=False) == []


def test_a_robot_behind_another_robot_cannot_say_that_nobody_is_there():
    t = HumanTracker(stand_memory=15.0)
    last = stood(t, (2.0, 2.0))
    t.update(last + 3.0, [])
    blocker = [(4.0, 2.0, 0.6)]                    # another robot between the viewer and the place
    t.see((6.0, 2.0, math.pi), [], blocker)
    assert len(t.positions(last + 3.0)) == 1
    t.see((6.0, 2.0, math.pi), [], [(4.0, 3.5, 0.6)])      # a robot beside the line: no cover
    assert t.positions(last + 3.0) == []
