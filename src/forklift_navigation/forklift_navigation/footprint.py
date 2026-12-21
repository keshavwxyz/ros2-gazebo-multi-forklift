"""Footprint polygons: load, point containment and distances (no ROS)."""

import math

import numpy as np
import yaml


def load_footprints(path):
    """Return {name: (N, 2) float array} from a footprints YAML file."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    result = {}
    for name, pts in data['footprints'].items():
        poly = np.asarray(pts, dtype=float)
        if poly.ndim != 2 or poly.shape[1] != 2 or len(poly) < 3:
            raise ValueError(f'footprint {name}: need >= 3 [x, y] points')
        result[name] = poly
    return result


def joint_footprint(own, side, spacing=1.2, load_width=2.4, partner_half=0.62,
                    partner_rear=-1.30, pad=0.05):
    """
    Return the footprint of a robot that carries one load together with a partner beside it.

    own: the `loaded` footprint (CCW, starts at the front left); side: +1 if the partner is on
    the left, -1 on the right; spacing: distance between the two robots (m); load_width: width
    of the shared load (it is centred between the robots). The outline covers the own robot, the
    whole load (its edge on the far side of the partner) and the partner (a box of half-width
    `partner_half` from `partner_rear` to the front of the own footprint). The partner and the
    load are part of the robot then: the scan self-filter removes them and Nav2 checks the
    whole formation against obstacles.
    """
    pts = np.asarray(own, dtype=float).copy()
    if side < 0:
        pts[:, 1] = -pts[:, 1]
        pts = pts[::-1]                                    # the mirror turns the order around
    front = float(pts[:, 0].max())
    far = max(spacing / 2.0 + load_width / 2.0, spacing + partner_half) + pad
    near = load_width / 2.0 - spacing / 2.0 + pad         # the load edge on the own side
    rear = min(float(pts[:, 0].min()), partner_rear)
    n = len(pts)
    start = next(i for i in range(n) if pts[i][1] < 0.0 and pts[i - 1][1] >= 0.0)
    run = []
    for k in range(n):
        x, y = pts[(start + k) % n]
        if y >= 0.0:
            break
        run.append((float(x), float(y)))                   # the own side, rear to front
    # the body up to the mast, then the shared load instead of the fork section
    chain = [(x, y) for x, y in run if x < 0.41 - 1e-9 or y <= -0.45]
    chain += [(0.41, -near), (front, -near)]
    poly = np.asarray([(front, far), (rear, far)] + chain, dtype=float)
    if side < 0:
        poly[:, 1] = -poly[:, 1]
        poly = poly[::-1]
    return poly


def circle_footprint(radius, sides=16):
    """
    Return a regular polygon (N, 2) whose inscribed circle has `radius` (m).

    It is the footprint of a planner that models the robot as a circle (nav2_params.yaml writes
    the same polygon as the `footprint` of the global costmap).
    """
    r = radius / math.cos(math.pi / sides)
    angles = 2.0 * math.pi * np.arange(sides) / sides
    return np.column_stack([r * np.cos(angles), r * np.sin(angles)])


def active_footprint(footprints, loaded, joint_side=0):
    """Return the footprint for the load state (and the partner side of a joint load, 0 = none)."""
    if loaded and joint_side:
        return joint_footprint(footprints['loaded'], 1 if joint_side > 0 else -1)
    return footprints['loaded' if loaded else 'unloaded']


def to_nav2_string(poly):
    """Format of the Nav2 costmap `footprint` parameter: '[[x, y], [x, y], ...]'."""
    return '[' + ', '.join(f'[{x:g}, {y:g}]' for x, y in poly) + ']'


def parse_nav2_string(text):
    return np.asarray(yaml.safe_load(text), dtype=float)


def contains(poly, points):
    """Even-odd point-in-polygon test, vectorized. points: (M, 2) -> (M,) bool."""
    pts = np.atleast_2d(np.asarray(points, dtype=float))
    x, y = pts[:, 0][:, None], pts[:, 1][:, None]
    x1, y1 = poly[:, 0][None, :], poly[:, 1][None, :]
    x2, y2 = np.roll(poly[:, 0], -1)[None, :], np.roll(poly[:, 1], -1)[None, :]
    crosses = (y1 > y) != (y2 > y)
    with np.errstate(divide='ignore', invalid='ignore'):
        x_at = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
    return np.count_nonzero(crosses & (x < x_at), axis=1) % 2 == 1


def edge_distance(poly, points):
    """Distance from each point to the polygon outline. points: (M, 2) -> (M,)."""
    pts = np.atleast_2d(np.asarray(points, dtype=float))[:, None, :]
    a = poly[None, :, :]
    b = np.roll(poly, -1, axis=0)[None, :, :]
    ab = b - a
    t = np.clip(np.sum((pts - a) * ab, axis=2) / np.sum(ab * ab, axis=2), 0.0, 1.0)
    closest = a + t[..., None] * ab
    return np.min(np.linalg.norm(pts - closest, axis=2), axis=1)


def inside_or_near(poly, points, margin):
    """Return True for points in the polygon or at `margin` or less from its outline."""
    return contains(poly, points) | (edge_distance(poly, points) <= margin)


def circumscribed_radius(poly):
    return float(np.max(np.linalg.norm(poly, axis=1)))


def self_hit_mask(ranges, angles, sensor_pose, poly, margin):
    """
    Mark the scan returns that are on the robot itself.

    ranges, angles: arrays with one value for each beam (angles in the sensor frame);
    sensor_pose: (x, y, yaw) of the sensor in the frame of the footprint. The function never
    marks ranges that are not finite.
    """
    ranges = np.asarray(ranges, dtype=float)
    sx, sy, syaw = sensor_pose
    a = np.asarray(angles, dtype=float) + syaw
    mask = np.zeros(len(ranges), bool)
    finite = np.isfinite(ranges)
    pts = np.column_stack([sx + ranges[finite] * np.cos(a[finite]),
                           sy + ranges[finite] * np.sin(a[finite])])
    if len(pts):
        mask[finite] = inside_or_near(poly, pts, margin)
    return mask
