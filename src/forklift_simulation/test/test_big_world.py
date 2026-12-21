"""
Checks of the big hall (30 x 32 m) made by scripts/make_big_world.py (no simulator).

The world, the map and the mission files of the big hall must agree: a deck with the face and the
height of the mission at each deck place, a marking at each floor pickup, the same faces in the
map, and free floor with room to turn at each staging pose and home. The aisles and the middle
gaps must have the widths of the design.
"""

import math
import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ET

import cv2
from forklift_task_manager.mission_config import load_mission
import numpy as np
import pytest
import yaml

PKG = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = PKG / 'scripts' / 'make_big_world.py'
WORLD = PKG / 'worlds' / 'warehouse_big.sdf'
MAPS = PKG.parent / 'forklift_navigation' / 'maps'
CONFIG = PKG.parent / 'forklift_task_manager' / 'config'
FLEET = PKG.parent / 'forklift_fleet' / 'config' / 'fleet.yaml'
MISSIONS = {name: load_mission(CONFIG / f'warehouse_mission_{name}.yaml')
            for name in ('big', 'big_out', 'big_carry', 'big_handover',
                         'big_handover_solo')}
META = yaml.safe_load((MAPS / 'warehouse_big.yaml').read_text())
IMG = cv2.imread(str(MAPS / META['image']), cv2.IMREAD_GRAYSCALE)
FREE_DIST = cv2.distanceTransform((IMG == 254).astype(np.uint8), cv2.DIST_L2, 5)
FLEET_CFG = yaml.safe_load(FLEET.read_text())['fleet_coordinator']['ros__parameters']
TURN_CLEAR = FLEET_CFG['turn_clear']          # m: below this a forklift cannot turn on the spot
PALLET_HALF = 0.4


def cell(x, y):
    res, (ox, oy) = META['resolution'], META['origin'][:2]
    return IMG.shape[0] - 1 - int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res))


def boxes(kind, models=None):
    """Return (name, x, y, z, sx, sy, sz) of each <kind> box of the given models."""
    out = []
    for m in ET.parse(WORLD).getroot().iter('model'):
        if models is not None and m.get('name') not in models:
            continue
        for item in m.iter(kind):
            size = item.find('geometry/box/size')
            if size is None or item.find('pose') is None:
                continue                               # the floor plane
            pose = [float(v) for v in item.find('pose').text.split()]
            assert pose[5] == 0.0, f'{item.get("name")}: the checks expect no yaw'
            out.append((item.get('name'), *pose[:3], *[float(v) for v in size.text.split()]))
    return out


DECKS = boxes('collision', ('island_1', 'island_2', 'wall_rack', 'dock_ramps'))


def deck_places(mission):
    """
    (name, pose, surface height, face offset) of all places on a deck.

    A transfer station of a handover is a marked place on the *floor*: it has no deck and no
    face. It is a floor place (the checks below treat it like a floor pickup).
    """
    out = [(k, d.pose, d.surface_height, d.face_offset) for k, d in mission.destinations.items()
           if d.surface_height > 0.0]
    for k, p in mission.pickups.items():
        h = mission.pickup_surface_height(k)
        if h > 0.0:
            out.append((k, p, h, mission.pickup_surfaces[k].face_offset))
    return out


def all_places(mission):
    return ([(k, p) for k, p in mission.pickups.items()]
            + [(k, d.pose) for k, d in mission.destinations.items()])


def face_y(pose, face_offset):
    assert abs(abs(pose.yaw) - math.pi / 2) < 1e-3, 'the big hall has only north/south faces'
    return pose.y + face_offset * math.sin(pose.yaw)


def free_radius(x, y):
    """Distance (m) from (x, y) to the nearest map cell that is not free floor."""
    row, col = cell(x, y)
    return float(FREE_DIST[row, col]) * META['resolution']


def test_the_big_files_are_current():
    result = subprocess.run([sys.executable, str(SCRIPT), '--check'], capture_output=True,
                            text=True, check=False)
    assert result.returncode == 0, result.stdout


def test_the_world_keeps_its_name_and_the_hall_is_30_by_32_m():
    root = ET.parse(WORLD).getroot()
    assert root.find('world').get('name') == 'warehouse'
    walls = {b[0]: b for b in boxes('collision', ('walls',))}
    north = walls['north'][2] - walls['north'][5] / 2
    south = walls['south'][2] + walls['south'][5] / 2
    east = walls['east'][1] - walls['east'][4] / 2
    west = walls['west'][1] + walls['west'][4] / 2
    assert (east - west, north - south) == (pytest.approx(30.0), pytest.approx(32.1))


@pytest.mark.parametrize('mission', MISSIONS)
def test_each_deck_place_has_a_deck_with_the_face_and_height_of_the_mission(mission):
    for name, p, height, offset in deck_places(MISSIONS[mission]):
        on = [b for b in DECKS if abs(p.x - b[1]) <= b[4] / 2 - PALLET_HALF
              and abs(p.y - b[2]) <= b[5] / 2
              and b[3] + b[6] / 2 == pytest.approx(height, abs=1e-6)]
        assert on, f'{name}: no deck at ({p.x}, {p.y}) at {height} m'
        face = face_y(p, offset)
        lower = [b for b in DECKS if abs(p.x - b[1]) <= b[4] / 2 and b[3] - b[6] / 2 < 0.05]
        side = (lambda b: b[2] + b[5] / 2) if math.sin(p.yaw) > 0 else (lambda b: b[2] - b[5] / 2)
        assert any(side(b) == pytest.approx(face, abs=0.01) for b in lower), \
            f'{name}: no solid face at y = {face:.2f} (face_offset {offset})'


@pytest.mark.parametrize('mission', MISSIONS)
def test_each_transfer_station_is_a_floor_place_with_a_marked_square(mission):
    """A station is a pickup and a destination at the same pose, on the floor, with a mark."""
    m = MISSIONS[mission]
    marks = [b for b in boxes('visual', ('floor',)) if 'transfer' in b[0]]
    for name in m.transfers:
        assert m.pickups[name] == m.destinations[name].pose
        assert m.destinations[name].surface_height == 0.0
        p = m.pickups[name]
        assert any(abs(p.x - b[1]) <= b[4] / 2 - PALLET_HALF + 0.01 and abs(p.y - b[2]) <= 0.01
                   for b in marks), f'{name}: no marking at ({p.x}, {p.y})'


def test_the_handover_station_has_room_for_a_pallet_and_both_robots():
    """Free floor around the load and its staging pose (the map), and 3 m between stations."""
    m = MISSIONS['big_handover']
    assert m.transfers, 'the big hall has no transfer station'
    for name in m.transfers:
        p = m.pickups[name]
        s = m.staging_pose(p)
        assert free_radius(p.x, p.y) >= PALLET_HALF + 0.5, f'{name}: the pallet does not fit'
        assert free_radius(s.x, s.y) >= TURN_CLEAR, f'{name}: no room to turn at the staging pose'
    xs = sorted(m.pickups[n].x for n in m.transfers)
    assert all(b - a >= 3.0 - 1e-6 for a, b in zip(xs, xs[1:]))


@pytest.mark.parametrize('mission', MISSIONS)
def test_each_floor_pickup_has_a_marking(mission):
    marks = [b for b in boxes('visual', ('floor',)) if 'marking' in b[0] and 'home' not in b[0]]
    m = MISSIONS[mission]
    for name, p in m.pickups.items():
        if m.pickup_surface_height(name) > 0.0:
            continue
        assert any(abs(p.x - b[1]) <= b[4] / 2 - PALLET_HALF + 0.01 and abs(p.y - b[2]) <= 0.01
                   for b in marks), f'{name}: no marking for a pallet at ({p.x}, {p.y})'


@pytest.mark.parametrize('mission', MISSIONS)
def test_the_map_has_the_face_of_each_deck_place(mission):
    for name, p, _, offset in deck_places(MISSIONS[mission]):
        y = face_y(p, offset)
        rows, cols = zip(*[cell(p.x, y + d) for d in (-0.1, 0.1)])
        patch = IMG[min(rows):max(rows) + 1, min(cols) - 1:max(cols) + 2]
        assert (patch == 0).any(), f'{name}: the face at ({p.x}, {y:.2f}) is not in the map'


@pytest.mark.parametrize('mission', MISSIONS)
def test_the_floor_pickups_are_free_floor_in_the_map(mission):
    m = MISSIONS[mission]
    for name, p in m.pickups.items():
        if m.pickup_surface_height(name) == 0.0:
            row, col = cell(p.x, p.y)
            assert IMG[row, col] == 254, f'{name}: a movable load must not be in the map'


def test_each_staging_pose_has_room_to_turn():
    m = MISSIONS['big']                         # all places of the hall
    for name, p in all_places(m):
        s = m.staging_pose(p)
        r = free_radius(s.x, s.y)
        assert r >= TURN_CLEAR, f'{name}: staging ({s.x:.2f}, {s.y:.2f}) has {r:.2f} m free'


def test_the_homes_of_fleet_yaml_are_free_floor_with_room_to_turn():
    for rid in FLEET_CFG['robots']:
        x, y, _ = FLEET_CFG[f'home.{rid}']
        assert free_radius(x, y) >= TURN_CLEAR, f'home of {rid} at ({x}, {y})'


def test_places_in_a_row_are_3_m_apart_or_parts_of_one_joint_load():
    m, carry = MISSIONS['big'], MISSIONS['big_carry']
    joint = {n for jl in carry.joint_loads for b in jl.parts
             for n in (carry.box(b).pickup, carry.box(b).destination)}
    for row in (m.pickups, {k: d.pose for k, d in m.destinations.items()}):
        pts = sorted({(round(p.y, 3), round(p.x, 3), k in joint) for k, p in row.items()})
        for (y0, x0, j0), (y1, x1, j1) in zip(pts, pts[1:]):
            if y0 == y1 and not (j0 and j1):
                assert x1 - x0 >= 3.0 - 1e-6, f'places at x = {x0} and {x1} (y = {y0})'


def test_the_middle_gaps_of_the_islands_are_8_2_m():
    for island in ('island_1', 'island_2'):
        lower = [b for b in boxes('collision', (island,)) if b[0].endswith('_lower')]
        inner = min(abs(b[1]) - b[4] / 2 for b in lower)
        assert 2 * inner == pytest.approx(8.2), island


def test_the_joint_load_bay_of_the_wall_rack_is_wide_enough_for_two_robots():
    """The 2.4 m load and two forklifts side by side (about 2.2 m) between the posts."""
    carry = MISSIONS['big_carry']
    xs = [carry.destinations[carry.box(b).destination].pose.x
          for jl in carry.joint_loads for b in jl.parts]
    middle = sum(xs) / len(xs)
    posts = [b[1] for b in boxes('collision', ('wall_rack',)) if '_post_' in b[0]]
    opening = min(x for x in posts if x > middle) - max(x for x in posts if x < middle) - 0.08
    assert opening >= 3.4, f'{opening:.2f} m between the posts of the joint bay'


def test_the_two_aisles_are_6_5_m_between_the_rack_faces():
    def span(model):
        lower = [b for b in boxes('collision', (model,)) if b[0].endswith('_lower')]
        return min(b[2] - b[5] / 2 for b in lower), max(b[2] + b[5] / 2 for b in lower)
    i1, i2, wall = span('island_1'), span('island_2'), span('wall_rack')
    assert i2[0] - i1[1] == pytest.approx(6.5)
    assert wall[0] - i2[1] == pytest.approx(6.5)


STOCK_RACKS = boxes('collision', ('stock_racks',))
STOCK_FLOOR = boxes('collision', ('stock_floor',))


def test_the_hall_has_stock_on_the_racks_and_on_the_floor():
    assert len(STOCK_RACKS) >= 30, 'the racks look empty'
    assert len(STOCK_FLOOR) >= 10


@pytest.mark.parametrize('mission', MISSIONS)
def test_no_stock_stands_on_a_deck_or_a_floor_place_of_a_mission(mission):
    m = MISSIONS[mission]
    used = {m.box(i).pickup for i in m.box_ids} | {m.box(i).destination for i in m.box_ids}
    for name, p, height, _ in deck_places(m):
        if name not in used:
            continue
        for b in STOCK_RACKS:
            bottom = b[3] - b[6] / 2
            assert not (abs(p.x - b[1]) < PALLET_HALF * 2 and abs(p.y - b[2]) < PALLET_HALF * 2
                        and abs(bottom - height) < 0.01), f'{name}: stock on its deck ({b[0]})'
    for name, p in m.pickups.items():
        if name in used and m.pickup_surface_height(name) == 0.0:
            for b in STOCK_FLOOR:
                assert math.hypot(p.x - b[1], p.y - b[2]) > 1.5, f'{name}: stock at {b[0]}'


def test_the_cargo_stays_under_the_next_deck_and_inside_the_rack():
    for name, x, y, z, sx, sy, sz in STOCK_RACKS:
        bottom, top = z - sz / 2, z + sz / 2
        assert top - bottom <= 1.0, f'{name}: {top - bottom:.2f} m is too high'
        limit = 1.275 if bottom < 1.0 else 2.2          # under the upper deck / the top plate
        assert top <= limit, f'{name}: top at {top:.2f} m'
        assert sx <= 0.81 and sy <= 0.81, f'{name}: wider than a pallet'


def test_the_stacks_on_the_floor_are_obstacles_in_the_map():
    for name, x, y, *_ in STOCK_FLOOR:
        row, col = cell(x, y)
        assert IMG[row, col] != 254, f'{name}: free floor in the map at ({x}, {y})'
