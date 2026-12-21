"""
Conflict primitives for the fleet (Python only, no ROS).

* ReservationTable: exclusive resources for a limited time (zones around the pickup,
  destination and home places). The table removes expired reservations. Thus, a lost
  robot cannot block a zone permanently. The owner renews its reservation while it uses
  the zone.
* path_conflict: does the planned path of one robot (next `lookahead` m) come nearer than
  `clearance` to the other robot or to the planned path of the other robot?
* choose_priority: deterministic right of way (a strict order: no cycle is possible).
    0. A person always has the priority (later: the robots yield to people).
    0b. A robot that picks or places cannot move now: it has the priority.
    1. A robot that stands in the zone to which the other robot goes has priority. It must
       go out of the zone before the other robot can come in. (If not, the yielding robot
       waits in the path. Measured in Gazebo: a head-on meeting in the home zone of one
       robot caused a livelock.)
    2. A robot that carries a load has priority (a stop with a load is more dangerous).
    3. A robot that is already in the zone that it holds has priority (it is committed).
    3b. The robot that reserved the zone first has priority over a robot that comes later.
    4. A robot that moves has priority over a robot that is stopped (thus, only one
       robot must start again).
    5. Stable tie-breaker: the robot with the lower id has priority.
* PairArbiter: the decision of a pair stays the same while the robots meet (hysteresis).
  The decision stays the same for the full conflict: the robots never yield in turns.
* DeadlockMonitor: a conflict is a deadlock only while the yielding robot stands in the way
  of the priority robot for `timeout` s (a few seconds) and the priority robot moved less than
  `min_progress` m in the last `window` s. A robot that waits out of the way is not a deadlock.
"""

from dataclasses import dataclass
import math


@dataclass
class Reservation:
    resource: str
    owner: str
    stamp: float
    expires: float
    direction: str = ''


class ReservationTable:

    def __init__(self, ttl=30.0):
        self.ttl = ttl
        self.items = {}

    def holder(self, resource, now):
        r = self.items.get(resource)
        return r.owner if r is not None and r.expires > now else ''

    def grant(self, resource, robot, now, direction=''):
        """Reserve (or renew) a resource. Return (granted, current holder)."""
        holder = self.holder(resource, now)
        if holder and holder != robot:
            return False, holder
        old = self.items.get(resource)
        stamp = old.stamp if old is not None and old.owner == robot and holder else now
        self.items[resource] = Reservation(resource, robot, stamp, now + self.ttl, direction)
        return True, robot

    def release(self, resource, robot):
        r = self.items.get(resource)
        if r is not None and r.owner == robot:
            del self.items[resource]
            return True
        return False

    def release_all(self, robot):
        for k in [k for k, r in self.items.items() if r.owner == robot]:
            del self.items[k]

    def expire(self, now):
        """Remove expired reservations and return them."""
        gone = [r for r in self.items.values() if r.expires <= now]
        for r in gone:
            del self.items[r.resource]
        return gone

    def held_by(self, robot, now):
        return [r.resource for r in self.items.values() if r.owner == robot and r.expires > now]


def trim_path(path, start, lookahead):
    """Points of `path` in the next `lookahead` m of travel, from the point nearest to `start`."""
    if not path:
        return []
    i0 = min(range(len(path)), key=lambda i: math.dist(path[i], start))
    out, travelled = [path[i0]], 0.0
    for a, b in zip(path[i0:], path[i0 + 1:]):
        travelled += math.dist(a, b)
        if travelled > lookahead:
            break
        out.append(b)
    return out


def path_conflict(pose_a, path_a, pose_b, path_b, clearance, lookahead):
    """
    Return (conflict, min_distance, point) if the path of A goes near B or the path of B.

    Poses are (x, y). Paths are lists of (x, y) in the shared map frame.
    """
    ahead_a = trim_path(path_a, pose_a, lookahead)
    ahead_b = trim_path(path_b, pose_b, lookahead) or [pose_b]
    best = (math.inf, None)
    for p in ahead_a:
        for q in [pose_b] + ahead_b:
            d = math.dist(p, q)
            if d < best[0]:
                best = (d, p)
    return best[0] < clearance, best[0], best[1]


def in_zone(pose, zone):
    return math.hypot(pose[0] - zone[0], pose[1] - zone[1]) <= zone[2]


def build_zones(places, radius, merge_distance=0.5):
    """
    Return (zones, alias) for the places of the warehouse.

    places: place id -> ((staging x, y), (load x, y)). The zone of a place is a circle around
    the point between its staging pose and its load. Places at the same position (the decks of
    one rack: the lower and the upper deck have the same staging pose) are ONE physical zone:
    they get the id of the first of them (`alias` place id -> zone id). Two robots that work at two
    decks of one rack must wait for each other, as for one place.
    """
    zones, alias, canonical = {}, {}, []
    for pid, (staging, load) in places.items():
        center = ((staging[0] + load[0]) / 2, (staging[1] + load[1]) / 2)
        same = next((c for c in canonical if math.dist(center, zones[c][:2]) < merge_distance),
                    None)
        if same is None:
            canonical.append(pid)
            zones[pid] = (center[0], center[1], radius)
            alias[pid] = pid
        else:
            zones[pid] = zones[same]
            alias[pid] = same
    return zones, alias


@dataclass
class Contender:
    robot_id: str
    carrying: bool = False
    inside_own_zone: bool = False
    moving: bool = False
    in_others_target: bool = False   # it stands in the zone to which the other robot goes
    manipulating: bool = False       # it picks or places: it cannot move when it is asked to
    holds_target: bool = False       # it reserved the zone to which the other robot goes
    human: bool = False              # a person: always the priority, never yields (later)


def choose_priority(a, b):
    """
    Return (priority_id, yielding_id, rule) for two robots in a conflict.

    The rules are a strict order, thus two robots never both have the priority, and a chain of
    robots has no cycle (a cyclic wait is not possible). The first rule that differs decides.
    """
    rules = (('a person is there', lambda c: c.human),
             ('working at its place (cannot move now)', lambda c: c.manipulating),
             ("must clear the other robot's destination zone", lambda c: c.in_others_target),
             ('carrying a load', lambda c: c.carrying),
             ('already inside its reserved zone', lambda c: c.inside_own_zone),
             ('reserved the zone first', lambda c: c.holds_target),
             ('already moving', lambda c: c.moving))
    for name, f in rules:
        if f(a) != f(b):
            return (a.robot_id, b.robot_id, name) if f(a) else (b.robot_id, a.robot_id, name)
    first, second = sorted((a.robot_id, b.robot_id))
    return first, second, 'robot-id tie-breaker'


class PairArbiter:
    """
    Keep the decision of each pair of robots while they are in each other's way (hysteresis).

    The decision is made once by choose_priority. It stays the same while the robots meet:
    every call within `hold` s of the last call returns the stored decision, even if the facts
    changed (a robot that stopped is not "moving" any more, the other robot passed the zone).
    Without this memory the priority changed from tick to tick, and the coordinator paused and
    resumed the two robots in turns every 1-3 s (seen in Gazebo). A person (`human`) always
    wins, and the robots yield. `override` records a swap (deadlock recovery).
    """

    def __init__(self, hold=8.0):
        self.hold = hold
        self.decisions = {}             # frozenset of two ids -> [priority, yielder, rule, seen]

    def decide(self, a, b, now):
        """Return (priority_id, yielding_id, rule)."""
        key = frozenset((a.robot_id, b.robot_id))
        d = self.decisions.get(key)
        if a.human != b.human:                       # a person beats the stored decision
            d = None
        if d is not None and now - d[3] <= self.hold:
            d[3] = now
            return d[0], d[1], d[2]
        pr, yl, rule = choose_priority(a, b)
        self.decisions[key] = [pr, yl, rule, now]
        return pr, yl, rule

    def peek(self, robot_a, robot_b, now):
        """Return the stored (priority_id, yielder_id, rule) of a pair, or None (no decision)."""
        d = self.decisions.get(frozenset((robot_a, robot_b)))
        return (d[0], d[1], d[2]) if d is not None and now - d[3] <= self.hold else None

    def override(self, priority_id, yielder_id, rule, now):
        self.decisions[frozenset((priority_id, yielder_id))] = [priority_id, yielder_id, rule,
                                                                now]

    def forget(self, robot_a, robot_b):
        self.decisions.pop(frozenset((robot_a, robot_b)), None)

    def expire(self, now):
        for key in [k for k, d in self.decisions.items() if now - d[3] > self.hold]:
            del self.decisions[key]


def disc_points(zone, spacing=0.2):
    """
    Return the (x, y) points of a filled disc: the keep-out area of a zone for the costmap.

    zone: (x, y, radius). The points are on a square grid with `spacing` m. This is smaller than
    the width of a robot, thus after the inflation of the costmap no route leads between points.
    """
    cx, cy, radius = zone
    n = int(radius / spacing)
    return [(cx + i * spacing, cy + j * spacing)
            for i in range(-n, n + 1) for j in range(-n, n + 1)
            if math.hypot(i * spacing, j * spacing) <= radius]


def path_enters_zone(path, zone, margin=0.0):
    """Return True if a point of the path (a list of (x, y)) is in the zone (plus `margin` m)."""
    return any(in_zone(p, (zone[0], zone[1], zone[2] + margin)) for p in path)


def reroute_verdict(now, started, timeout, path, zone, nav_active, margin=0.3, distance=None,
                    stop_distance=0.0):
    """
    Judge a reroute that started at `started` (a keep-out area was given to the robot).

    Return 'rerouted' (the new plan of the robot does not enter the zone), 'give_up' (the robot
    does not navigate; or `timeout` s passed and the plan still enters the zone or there is no
    plan; or the robot came nearer than `stop_distance` m to the edge of the zone, `distance`:
    the robot must not drive on towards the zone while Nav2 looks for a route, it waits as
    before) or 'pending' (Nav2 has not planned again yet).
    """
    if not nav_active:
        return 'give_up'
    if path and not path_enters_zone(path, zone, margin):
        return 'rerouted'
    if distance is not None and distance <= stop_distance:
        return 'give_up'
    return 'give_up' if now - started >= timeout else 'pending'


def task_zones(pickup_zone, destination_zone, picked):
    """
    Return the zones that a task still needs: both before the pickup, only the destination after.

    A robot that works for the task needs these places to itself. The coordinator does not give a
    second task that needs the same zone to a second robot at the same time (for example, the
    two decks of one rack have one zone): the second robot would drive to the same staging pose.
    """
    return {destination_zone} if picked else {pickup_zone, destination_zone}


class DeadlockMonitor:
    """
    Detect a deadlock from its cause, not from the age of the conflict.

    The yielding robot waits for the priority robot to pass. That is fine as long as the priority
    robot moves, or as long as the yielding robot stands out of its way. It is a deadlock only
    while the yielding robot stands in the way of the priority robot (`blocking`) AND the
    priority robot does not move (less than `min_progress` m in `window` s). The coordinator
    asks this at each cycle (0.5 s). The deadlock is reported after the robot has blocked for
    `timeout` s (a few seconds, no minute). `start` begins a new count after a recovery step.
    """

    def __init__(self, timeout=8.0, window=6.0, min_progress=0.2):
        self.timeout, self.window, self.min_progress = timeout, window, min_progress
        self.started = None
        self.blocked_since = None
        self.track = []                 # (t, (x, y)) of the priority robot

    def start(self, now):
        self.started, self.track, self.blocked_since = now, [], None

    def update(self, now, priority_pose, blocking=True):
        """Record the pose of the priority robot; `blocking`: the yielding robot is in its way."""
        self.track.append((now, priority_pose))
        self.track = [(t, p) for t, p in self.track if now - t <= self.window]
        if not blocking:
            self.blocked_since = None
        elif self.blocked_since is None:
            self.blocked_since = now

    def waited(self, now):
        return 0.0 if self.started is None else now - self.started

    def deadlocked(self, now):
        if (self.started is None or self.blocked_since is None
                or now - self.blocked_since < self.timeout or not self.track):
            return False
        if now - self.track[0][0] < self.window * 0.8:
            return False               # the history is not sufficient yet
        moved = max(math.dist(self.track[0][1], p) for _, p in self.track)
        return moved < self.min_progress
