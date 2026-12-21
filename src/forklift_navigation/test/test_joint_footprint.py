"""The footprint of two forklifts that carry one wide load: it covers the load and the partner."""

from pathlib import Path

from forklift_navigation.footprint import (active_footprint, contains, inside_or_near,
                                           joint_footprint, load_footprints)
import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]
FILES = ['footprints.yaml', 'footprints_mecanum.yaml']


def footprints(name):
    return load_footprints(PKG / 'config' / name)


def box(x0, x1, y0, y1, n=6):
    """Return a grid of points inside a rectangle (corners and edges included)."""
    return np.array([(x, y) for x in np.linspace(x0, x1, n) for y in np.linspace(y0, y1, n)])


@pytest.mark.parametrize('name', FILES)
@pytest.mark.parametrize('side', [1, -1])
def test_covers_the_own_robot_the_whole_load_and_the_partner(name, side):
    poly = joint_footprint(footprints(name)['loaded'], side)
    s = side
    own = footprints(name)['loaded']
    assert inside_or_near(poly, own, 1e-6).all(), 'the own robot'
    # the load: 2.4 m wide, centred 0.6 m on the partner side, in front of the shanks
    load = box(0.41, 1.18, -0.6, 1.8)
    load[:, 1] *= s
    assert contains(poly, load).all(), 'the whole load'
    # the partner: wheels at 1.2 m (half-width 0.61), rear to the mast
    partner = box(-1.25, 0.41, 0.6, 1.81)
    partner[:, 1] *= s
    assert contains(poly, partner).all(), 'the partner robot'


@pytest.mark.parametrize('side', [1, -1])
def test_does_not_reach_the_far_side_of_the_own_robot(side):
    poly = joint_footprint(footprints('footprints.yaml')['loaded'], side)
    outside = np.array([(0.8, -side * 1.0), (-0.5, -side * 1.0), (0.8, side * 2.1),
                        (-1.6, 0.0), (1.6, 0.0)])
    assert not contains(poly, outside).any()


def test_the_active_footprint_follows_the_state():
    f = footprints('footprints.yaml')
    assert active_footprint(f, False, 1) is f['unloaded'], 'no load: the own footprint'
    assert active_footprint(f, True, 0) is f['loaded']
    assert np.allclose(active_footprint(f, True, -1), joint_footprint(f['loaded'], -1))


def test_mirror_is_a_mirror():
    f = footprints('footprints.yaml')['loaded']
    left, right = joint_footprint(f, 1), joint_footprint(f, -1)
    probe = box(-1.3, 1.4, -1.8, 1.8, n=15)
    mirrored = probe * np.array([1.0, -1.0])
    assert (contains(left, probe) == contains(right, mirrored)).all()
