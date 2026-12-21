"""Tests of the pull-over spots (no ROS)."""

import math

from forklift_fleet.pullover import (ClearanceMap, escape_move, find_pullover, segment_distance,
                                     StallTimer)
import numpy as np
import pytest


def hall(width_m=16.0, height_m=12.0, res=0.05, blocks=()):
    """Make a hall with walls and blocks (x0, y0, x1, y1), the origin at the south-west corner."""
    h, w = int(height_m / res), int(width_m / res)
    image = np.full((h, w), 254, np.uint8)
    image[:3, :], image[-3:, :], image[:, :3], image[:, -3:] = 0, 0, 0, 0
    for x0, y0, x1, y1 in blocks:
        image[h - int(y1 / res):h - int(y0 / res), int(x0 / res):int(x1 / res)] = 0
    return ClearanceMap.from_image(image, res, (0.0, 0.0))


def test_the_clearance_is_the_distance_to_the_nearest_obstacle():
    cmap = hall()
    # the walls are 0.15 m thick: the free space ends at their inner face
    assert cmap.at(8.0, 6.0) == pytest.approx(5.85, abs=0.1)     # the middle of the hall
    assert cmap.at(1.0, 6.0) == pytest.approx(0.85, abs=0.1)     # 1 m from the west wall
    assert cmap.at(-1.0, 6.0) == 0.0                              # outside the map
    unknown = np.full((100, 100), 254, np.uint8)
    unknown[40:60, 40:60] = 205                                   # unknown counts as an obstacle
    assert ClearanceMap.from_image(unknown, 0.05, (0, 0)).at(2.5, 2.5) == 0.0


def test_a_spot_beside_the_way_far_from_the_priority_robot_and_free_of_walls():
    cmap = hall()
    path = [(x / 2, 6.0) for x in range(8, 24)]                  # the priority robot drives east
    pose = (8.0, 6.3)                                            # the yielding robot stands in it
    spot = find_pullover(cmap, pose, path + [(4.0, 6.0)])
    assert spot is not None
    x, y, yaw = spot
    assert cmap.at(x, y) >= 1.8
    assert min(math.dist((x, y), p) for p in path) >= 3.2
    assert y > 6.3                                               # it goes away from the path
    assert math.dist(pose, (x, y)) < 5.0                         # and it is near


def test_the_way_to_the_spot_does_not_cross_the_path_of_the_priority_robot():
    cmap = hall()
    path = [(x / 2, 6.0) for x in range(4, 28)]
    pose = (8.0, 5.6)                                            # south of the path
    x, y, _ = find_pullover(cmap, pose, path)
    assert y < 6.0                                               # the spot is also south


def test_spots_in_an_avoided_zone_are_not_chosen():
    cmap = hall()
    pose = (8.0, 6.0)
    free = find_pullover(cmap, pose, [(8.0, 6.0)])
    zone = (free[0], free[1], 2.0)
    other = find_pullover(cmap, pose, [(8.0, 6.0)], avoid_zones=[zone])
    assert math.dist(other[:2], free[:2]) > 0.4
    assert math.dist(other[:2], (zone[0], zone[1])) >= 2.5


def test_no_spot_if_the_aisle_is_too_narrow():
    cmap = hall(blocks=[(0.0, 0.0, 16.0, 5.0), (0.0, 7.0, 16.0, 12.0)])    # a 2 m aisle
    assert find_pullover(cmap, (8.0, 6.0), [(2.0, 6.0)]) is None


def test_the_yaw_points_along_the_way():
    cmap = hall()
    x, y, yaw = find_pullover(cmap, (8.0, 6.3), [(8.0, 6.0)])
    assert yaw == pytest.approx(math.atan2(y - 6.3, x - 8.0))


def test_the_distance_to_a_segment():
    assert segment_distance((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)
    assert segment_distance((-1.0, 0.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)  # the end
    assert segment_distance((3.0, 4.0), (0.0, 0.0), (0.0, 0.0)) == pytest.approx(5.0)    # a point


def test_a_spot_that_needs_a_small_turn_is_preferred():
    cmap = hall()
    pose = (8.0, 6.0)
    avoid = [(9.5, 6.0)]                 # a person ahead of a robot that looks to +x

    def turn(spot, heading):
        d = math.atan2(spot[1] - pose[1], spot[0] - pose[0]) - heading
        return abs(math.atan2(math.sin(d), math.cos(d)))
    without = find_pullover(cmap, pose, avoid, min_clear=1.0, corridor=2.5, max_distance=6.0)
    with_turn = find_pullover(cmap, pose, avoid, min_clear=1.0, corridor=2.5, max_distance=6.0,
                              heading=0.0, turn_cost=3.0)
    assert without is not None and with_turn is not None
    assert turn(with_turn, 0.0) <= math.pi / 2 + 0.1      # never a turn to the back
    assert turn(with_turn, 0.0) <= turn(without, 0.0) + 1e-6


COLUMN = [(7.85, 5.85, 8.15, 6.15)]            # a column of 0.3 m in the middle of the hall


def test_a_robot_with_room_to_turn_does_not_move():
    assert escape_move(hall(blocks=COLUMN), (4.0, 3.0, 0.0)) is None


def test_a_robot_next_to_a_column_goes_away_from_it_straight():
    cmap = hall(blocks=COLUMN)
    # 1.4 m south of the column, facing away from it (south-east): forward gives room
    away = escape_move(cmap, (8.0, 4.6, -0.8))
    assert away is not None and away > 0
    x, y = 8.0 + math.cos(-0.8) * away, 4.6 + math.sin(-0.8) * away
    assert cmap.at(x, y) >= 1.7
    # facing the column (north): the fork tips would hit it, so it backs up
    toward = escape_move(cmap, (8.0, 4.6, math.pi / 2))
    assert toward is not None and toward < 0


def test_no_move_when_the_way_is_blocked():
    # a pocket between a block and a column: no straight way to a place with room
    cmap = hall(blocks=COLUMN + [(5.0, 3.0, 11.0, 3.6)])
    assert escape_move(cmap, (8.0, 4.4, math.pi / 2), max_dist=0.4) is None


def test_stall_timer_counts_only_navigation_and_keeps_the_time_over_pauses():
    t = StallTimer()
    pose = (1.0, 1.0, 0.0)
    assert t.update(0.0, pose, True, False) == 0.0           # the anchor
    assert t.update(0.4, pose, True, False) == pytest.approx(0.4)
    assert t.update(0.8, pose, False, True) == pytest.approx(0.4)    # a pause: unchanged
    assert t.update(1.2, pose, False, True) == pytest.approx(0.4)
    assert t.update(1.6, pose, True, False) == pytest.approx(0.8)    # navigating again
    assert t.update(2.0, (1.4, 1.0, 0.0), True, False) == 0.0        # it moved 0.4 m: restart
    assert t.update(2.4, (1.4, 1.0, 0.0), True, False) == pytest.approx(0.4)
    assert t.update(2.8, (1.4, 1.0, 0.0), False, False) == 0.0       # it picks or idles: reset
    assert t.update(3.2, (1.4, 1.0, 0.0), True, False) == 0.0
    assert t.update(3.6, (1.4, 1.0, 1.0), True, False) == 0.0        # it turned 1 rad: restart
