"""
Pull-over spots: where a robot goes when it is in the way of another robot (no ROS).

A robot that must give way and stands in the way of the priority robot must not wait there:
the priority robot would wait for it, and two robots with long forks block each other in an
aisle for minutes. It goes to a free place beside the way and waits there. The place comes from
the static map of the warehouse:

  * far from walls, racks and columns: `min_clear` m of free space around it (the circumscribed
    radius of a robot with its forks is 1.44 m);
  * far from the poses and the planned paths of the robots that it must not disturb (and from the
    zones where they work): `corridor` m (two robots with forks need about 3 m between their
    centres when they pass);
  * near: the shortest travel, and on the way the robot only goes away from the path of the
    priority robot (it never crosses it).

The same function serves for a person later: the "path" is where the person walks.
"""

import math
import os

import cv2
import numpy as np
import yaml


class ClearanceMap:
    """Free space of the static map: the distance (m) from each cell to the nearest obstacle."""

    def __init__(self, clearance, resolution, origin):
        self.clearance = clearance            # numpy array, row 0 = the top (max y) of the image
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))

    @classmethod
    def from_yaml(cls, yaml_path):
        """Load a map of nav2_map_server (the image must be a PGM/PNG next to the YAML file)."""
        with open(yaml_path, encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        image = cv2.imread(os.path.join(os.path.dirname(yaml_path), meta['image']),
                           cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise FileNotFoundError(f'map image of {yaml_path}')
        return cls.from_image(image, meta['resolution'], meta['origin'],
                              negate=bool(meta.get('negate', 0)))

    @classmethod
    def from_image(cls, image, resolution, origin, negate=False):
        """Free = a light pixel (254). Occupied (0) and unknown (205) both count as obstacles."""
        free = (image if not negate else 255 - image) >= 250
        distance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5)
        return cls(distance * resolution, resolution, origin)

    def cell(self, x, y):
        col = int((x - self.origin[0]) / self.resolution)
        row = self.clearance.shape[0] - 1 - int((y - self.origin[1]) / self.resolution)
        return row, col

    def at(self, x, y):
        """Free space (m) around the point; 0 outside the map."""
        row, col = self.cell(x, y)
        h, w = self.clearance.shape
        return float(self.clearance[row, col]) if 0 <= row < h and 0 <= col < w else 0.0

    def candidates(self, min_clear, stride_m=0.5):
        """Return the (x, y) points with at least `min_clear` m of free space, on a grid."""
        stride = max(1, int(round(stride_m / self.resolution)))
        h, w = self.clearance.shape
        rows, cols = np.nonzero(self.clearance[::stride, ::stride] >= min_clear)
        return [(self.origin[0] + (c * stride + 0.5) * self.resolution,
                 self.origin[1] + (h - 1 - r * stride + 0.5) * self.resolution)
                for r, c in zip(rows, cols)]


def _nearest(points, p):
    return min((math.dist(p, q) for q in points), default=math.inf)


def find_pullover(cmap, pose, avoid_points, avoid_zones=(), min_clear=1.8, corridor=3.2,
                  max_distance=14.0, path_clear=1.0, heading=None, turn_cost=1.5):
    """
    Return the (x, y, yaw) of a place for the robot at `pose` (x, y), or None.

    avoid_points: (x, y) poses and path points of the robots (and persons) that the robot must
    not disturb; avoid_zones: (x, y, radius) zones where they work. The place is at least
    `corridor` m from the points and outside the zones (+ 0.5 m). The straight way to it keeps
    `path_clear` m of free space and never comes nearer to the points (it goes away from them).
    The yaw is the direction of the way.

    heading: the yaw of the robot. A spot that the robot reaches by a big turn costs more
    (`turn_cost` m for each radian): a forklift with long forks turns on the spot to go
    backwards, and that takes time and looks silly. Without a heading, the nearest spot wins.
    """
    best = None
    start_dist = _nearest(avoid_points, pose)
    for cand in cmap.candidates(min_clear):
        travel = math.dist(pose, cand)
        cost = travel
        if heading is not None:
            turn = math.atan2(cand[1] - pose[1], cand[0] - pose[0]) - heading
            cost += turn_cost * abs(math.atan2(math.sin(turn), math.cos(turn)))
        if travel > max_distance or (best is not None and cost >= best[0]):
            continue
        if _nearest(avoid_points, cand) < corridor:
            continue
        if any(math.dist(cand, (z[0], z[1])) < z[2] + 0.5 for z in avoid_zones):
            continue
        if not _way_is_ok(cmap, pose, cand, avoid_points, start_dist, path_clear):
            continue
        best = (cost, cand)
    if best is None:
        return None
    cand = best[1]
    return cand[0], cand[1], math.atan2(cand[1] - pose[1], cand[0] - pose[0])


def _way_is_ok(cmap, a, b, avoid_points, start_dist, path_clear):
    """Check that the straight way is free and only goes away from the points."""
    length = math.dist(a, b)
    peak = start_dist
    for i in range(1, int(length / 0.4) + 2):
        t = min(1.0, i * 0.4 / length) if length > 1e-9 else 1.0
        p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if cmap.at(*p) < path_clear:
            return False
        d = _nearest(avoid_points, p)
        if d < peak - 0.25:                  # it came nearer after it was farther: it crosses
            return False
        peak = max(peak, d)
    return True


def segment_distance(point, a, b):
    """Return the distance from `point` to the segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 < 1e-12:
        return math.dist(point, a)
    u = max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length2))
    return math.dist(point, (a[0] + u * dx, a[1] + u * dy))


def escape_move(cmap, pose, need=1.7, max_dist=1.2, step=0.2, front=1.45, rear=1.25, tip=0.25,
                body=0.6):
    """
    Return the straight move (m, + forward, - back) that gives a robot room to turn, or None.

    A robot with its forks (and a load) sweeps a circle of about 1.6 m when it turns on the spot.
    Where the static map has less than `need` m of free space (next to a column, a rack, a wall)
    it cannot turn: Nav2 refuses the rotation and the robot stands. The move is the shortest one
    along the heading (forward or back) that ends at a place with `need` m of free space. The
    way must be free: `body` m around the centre and `tip` m at the fork tips (forward) or the
    rear face (back). None if there is enough room already, or no such move up to `max_dist`.
    """
    x, y, yaw = pose
    if cmap.at(x, y) >= need:
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    for i in range(1, int(round(max_dist / step)) + 1):
        best = None
        for sign in (1.0, -1.0):
            free = True
            for j in range(1, i + 1):
                d = sign * j * step
                lead = sign * ((front if sign > 0 else rear) + j * step)
                if (cmap.at(x + c * d, y + s * d) < body
                        or cmap.at(x + c * lead, y + s * lead) < tip):
                    free = False
                    break
            room = cmap.at(x + c * sign * i * step, y + s * sign * i * step)
            if free and room >= need and (best is None or room > best[0]):
                best = (room, sign * i * step)
        if best is not None:
            return best[1]
    return None


class StallTimer:
    """
    Count the seconds that a robot tried to navigate without moving.

    The time of a pause (a person, another robot) does not count and does not reset the count:
    each pause cancels the Nav2 goal, and Nav2 starts its own progress check again with the new
    goal, so a robot that is stopped every few seconds never reaches the recovery of Nav2. The
    count restarts when the robot moves `move` m or turns `turn` rad, or when it does something
    else than navigate (pick, place, idle).
    """

    def __init__(self, move=0.25, turn=0.5):
        self.move, self.turn = move, turn
        self.anchor, self.time, self.last = None, 0.0, None

    def reset(self):
        self.anchor, self.time = None, 0.0

    def update(self, now, pose, navigating, paused):
        dt = 0.0 if self.last is None else max(0.0, min(now - self.last, 0.5))
        self.last = now
        if not navigating and not paused:
            self.reset()
            return 0.0
        if self.anchor is not None:
            turned = abs(math.atan2(math.sin(pose[2] - self.anchor[2]),
                                    math.cos(pose[2] - self.anchor[2])))
            if math.dist(pose[:2], self.anchor[:2]) < self.move and turned < self.turn:
                if navigating:
                    self.time += dt
                return self.time
        self.anchor, self.time = tuple(pose), 0.0
        return 0.0
