"""
Find people in a 2D LiDAR scan (no ROS).

A person is a small cluster of scan points that the static map does not explain and that
no robot of the fleet explains: the points are far from every wall and rack of the map, far from
the other robots and far from the places where pallets stand. The cluster must have the size of
a person (a body or a pair of legs: 0.15 to 0.7 m; a pallet is 0.8 m wide, a wall or a rack is
part of the map). The detection works with one scan; the coordinator keeps the people for a
short time (`HumanTracker`).

This is a simple detector. Limits: a person standing close to a wall (less than `min_clear`) or
at a pallet place is not found; a person that stands behind a robot is hidden from this robot
(the other robot may see them); a bag or a barrel of the size of a person is a person for it.
"""

import math


def scan_points(ranges, angle_min, angle_increment, pose, sensor_x=0.0, min_range=0.3,
                max_range=10.0):
    """Return [(x, y)] in the map frame of the valid beams, in scan order (None for a gap)."""
    x, y, yaw = pose
    sx, sy = x + sensor_x * math.cos(yaw), y + sensor_x * math.sin(yaw)
    points = []
    for i, r in enumerate(ranges):
        if not (min_range <= r <= max_range) or math.isnan(r):
            points.append(None)
            continue
        a = yaw + angle_min + i * angle_increment
        points.append((sx + r * math.cos(a), sy + r * math.sin(a)))
    return points


def load_circles(x, y, yaw, span, reach=0.6, step=0.6, radius=0.55):
    """
    Return the circles (x, y, r) that cover a wide joint load that stands at (x, y, yaw).

    The face of a load that is 2.4 m wide breaks into pieces of person size in a scan (the pockets
    of the pallet), so the scan points on the load must not be taken for a person. The load
    stands along its y axis (-sin yaw, cos yaw); `span` is the distance of the outer parts.
    """
    n = int(math.ceil((span / 2 + reach) / step))
    return [(x - k * step * math.sin(yaw), y + k * step * math.cos(yaw), radius)
            for k in range(-n, n + 1)]


def carried_load_circles(pose, depth=(0.7, 1.2, 1.7), half_width=1.8, step=0.6, radius=0.55):
    """
    Return the circles (x, y, r) of the area in front of a robot where a joint load is carried.

    Two robots carry a load 2.4 m wide: the scan of each robot sees the pieces of it (its own half
    and the half of the partner) in front of the forks, and the pieces look like people. `pose` is
    (x, y, yaw) of the robot; the circles lie `depth` m ahead, from -half_width to +half_width.
    """
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    n = int(round(half_width / step))
    return [(x + d * c - k * step * s, y + d * s + k * step * c, radius)
            for d in depth for k in range(-n, n + 1)]


def detect_humans(points, cmap, exclude=(), min_clear=0.4, gap=0.25, min_points=3,
                  min_size=0.15, max_size=0.7):
    """
    Return the centres [(x, y)] of the person-sized clusters of the scan points.

    points: the output of scan_points; cmap: ClearanceMap of the static map; exclude: (x, y, r)
    circles that explain points (other robots, pallet places). Points with less than `min_clear`
    m of free space around them lie on a wall or a rack of the map and are not used.
    """
    clusters, current, last = [], [], None
    for p in points:
        keep = (p is not None and cmap.at(*p) >= min_clear
                and not any(math.dist(p, (e[0], e[1])) <= e[2] for e in exclude))
        if not keep:
            if current:
                clusters.append(current)
            current, last = [], None
            continue
        if last is not None and math.dist(p, last) > gap:
            clusters.append(current)
            current = []
        current.append(p)
        last = p
    if current:
        clusters.append(current)
    found = []
    for c in clusters:
        if len(c) < min_points:
            continue
        xs, ys = [p[0] for p in c], [p[1] for p in c]
        size = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if min_size <= size <= max_size:
            found.append((sum(xs) / len(xs), sum(ys) / len(ys)))
    return found


class HumanTracker:
    """
    Keep the people that were seen in the last `timeout` s (merged within `merge` m).

    A person counts only after `min_hits` detections (the robots report 5 times a second): a
    ghost of one scan (a pallet edge, a reflection) never stops a robot. In a recording of a
    mission without any person, 3 of 542 detections were outside the pallet places, and each
    of them was seen once. The tracker also estimates the velocity of each person (smoothed).
    """

    def __init__(self, timeout=1.5, merge=0.8, min_hits=3, stand_memory=0.0, stand_speed=0.25):
        self.timeout, self.merge, self.min_hits = timeout, merge, min_hits
        # A person who stood still when the last robot lost sight of them stays for up to
        # `stand_memory` s (0 = off) or until a robot looks at the place and sees nobody
        # (`see`): a person does not vanish, a robot that reverses or turns only stops seeing them.
        self.stand_memory, self.stand_speed = stand_memory, stand_speed
        self.people = []                 # [(t, (x, y), hits, (vx, vy))]
        self.remembered = []             # [(t, (x, y))] people who stood when they were lost
        self.history = []                # [(t, (x, y))] where confirmed people walked

    def update(self, now, detections):
        if self.stand_memory > 0:
            for t, p, hits, v in self.people:
                if now - t > self.timeout and hits >= self.min_hits \
                        and math.hypot(*v) < self.stand_speed:
                    self.remembered.append((t, p))
            self.remembered = [(t, p) for t, p in self.remembered
                               if now - t <= self.stand_memory
                               and not any(math.dist(p, d) <= self.merge for d in detections)]
        self.people = [e for e in self.people if now - e[0] <= self.timeout]
        self.history = [(t, p) for t, p in self.history if now - t <= 120.0]
        for d in detections:
            for i, (t, p, hits, v) in enumerate(self.people):
                if math.dist(p, d) <= self.merge:
                    dt = now - t
                    if dt > 0.05:
                        v = (0.8 * v[0] + 0.2 * (d[0] - p[0]) / dt,
                             0.8 * v[1] + 0.2 * (d[1] - p[1]) / dt)
                    self.people[i] = (now, d, hits + 1, v)
                    if hits + 1 >= self.min_hits and all(
                            math.dist(d, q) > 0.4 for _, q in self.history[-200:]):
                        self.history.append((now, d))
                    break
            else:
                self.people.append((now, d, 1, (0.0, 0.0)))

    def trail(self, now, memory=90.0):
        """Return the points where people walked in the last `memory` s (a patrol comes back)."""
        return [p for t, p in self.history if now - t <= memory]

    def see(self, pose, detections, blockers=(), fov=math.radians(50.0), near=1.0, far=4.5):
        """
        Forget the remembered people that a robot at `pose` (x, y, yaw) looks at and does not see.

        `detections` are the people that this robot sees now (an empty list is a scan without
        any). The place must be in front of the robot, `near` to `far` m away, and the line of
        sight must be free of `blockers` (circles (x, y, r), for example the other robots: a
        robot that stands between does not see the person, so it cannot say that nobody is there).
        """
        x, y, yaw = pose
        keep = []
        for t, p in self.remembered:
            d = math.dist(p, (x, y))
            bearing = math.atan2(p[1] - y, p[0] - x) - yaw
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            looked_at = near <= d <= far and abs(bearing) <= fov
            hidden = any(_segment_distance((x, y), p, (bx, by)) < br for bx, by, br in blockers)
            if not looked_at or hidden or any(
                    math.dist(p, q) <= self.merge + 0.4 for q in detections):
                keep.append((t, p))
        self.remembered = keep

    def positions(self, now, remembered=True):
        """Return the people that are seen (and, with `remembered`, the ones who stood)."""
        return [p for p, v in self.tracks(now, remembered)]

    def tracks(self, now, remembered=True):
        """Return [(position, velocity)] of the confirmed people."""
        out = [(p, v) for t, p, hits, v in self.people
               if now - t <= self.timeout and hits >= self.min_hits]
        if remembered:
            out += [(p, (0.0, 0.0)) for t, p in self.remembered if now - t <= self.stand_memory]
        return out


def _segment_distance(a, b, point):
    """Return the distance (m) of `point` to the segment from a to b."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    u = 0.0 if length2 == 0.0 else max(0.0, min(1.0, (
        (point[0] - ax) * dx + (point[1] - ay) * dy) / length2))
    return math.hypot(point[0] - (ax + u * dx), point[1] - (ay + u * dy))


def predicted_way(position, velocity, horizon=6.0, min_speed=0.25, spacing=0.5):
    """
    Return the points of the way that a walking person goes in `horizon` s (a straight line).

    A person who stands (speed below `min_speed`) has no way: the list is empty.
    """
    speed = math.hypot(*velocity)
    if speed < min_speed:
        return []
    ux, uy = velocity[0] / speed, velocity[1] / speed
    n = max(1, int(speed * horizon / spacing))
    return [(position[0] + ux * spacing * i, position[1] + uy * spacing * i)
            for i in range(n + 1)]
