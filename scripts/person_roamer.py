#!/usr/bin/env python3
"""
A person who walks to random places of the Gazebo hall along planned routes (test prop).

Like scripts/person_walker.py (one static block figure, moved with the Gazebo pose service
through ros_gz_bridge at 20 Hz), but instead of walking to and fro on one line the person
  * chooses a random goal in the free space of the static map (not near a wall, a rack, a column,
    or a place where a pallet stands) that is at least 5 m away,
  * plans a route to it (A* on a grid of 0.25 m, then a straight-line shortcut of the way
    points) and walks it at `--speed` m/s,
  * keeps `--keep` m from the outline of every forklift (body, mast and forks) in the plan, and
    checks the next 1.6 m of its route at every step,
  * if a forklift is in the way, it stops; after `--patience` s it plans a new route around the
    forklifts; if there is none, it waits (after `--give-up` s it chooses another goal),
  * rests 1 to 3 s at its goal and chooses the next.
`--seed` makes the sequence of goals repeatable. `--log file.csv` records the person and the
robots (10 Hz) for scripts/person_test.py.
Start: source scripts/env.sh; python3 scripts/person_roamer.py   (the simulation must run, with
ros_gz_bridge for /world/warehouse/set_pose).
"""

import argparse
import csv
import heapq
import math
import os
import random
import time

from ament_index_python.packages import get_package_share_directory
from forklift_fleet.pullover import ClearanceMap
from forklift_interfaces.msg import RobotStatus
from forklift_task_manager.mission_config import default_mission_path, load_mission
from geometry_msgs.msg import Pose
from person_walker import distance_to_robots, outline_distance, PERSON, remove, spawn
import rclpy
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose

CELL = 0.25                 # m, the grid of the planner
WALL = 0.6                  # m of free space around a route point (the person is 0.25 m)
PALLET = 1.3                # m around a place where a pallet may stand
INSET = 0.4                 # m: the person keeps this far from the edge of the map image


class Planner:
    """A* on a grid of the free space of the static map."""

    def __init__(self, cmap, places):
        self.cmap = cmap
        # The area is the image of the map (the hall), a little smaller.
        rows, cols = cmap.clearance.shape
        self.x0 = cmap.origin[0] + INSET
        self.y0 = cmap.origin[1] + INSET
        self.x1 = cmap.origin[0] + cols * cmap.resolution - INSET
        self.y1 = cmap.origin[1] + rows * cmap.resolution - INSET
        self.nx, self.ny = int((self.x1 - self.x0) / CELL) + 1, int((self.y1 - self.y0) / CELL) + 1
        self.static_ok = {}
        for i in range(self.nx):
            for j in range(self.ny):
                p = self.point(i, j)
                self.static_ok[(i, j)] = (cmap.at(*p) >= WALL
                                          and all(math.dist(p, q) > PALLET for q in places))

    def point(self, i, j):
        return self.x0 + i * CELL, self.y0 + j * CELL

    def cell(self, p):
        return (int(round((p[0] - self.x0) / CELL)), int(round((p[1] - self.y0) / CELL)))

    def blocked_cells(self, robots, keep):
        """Return the cells that are within `keep` m of the outline of a forklift."""
        blocked = set()
        for r in robots:
            ci, cj = self.cell(r[:2])
            reach = int(3.0 / CELL)
            for i in range(ci - reach, ci + reach + 1):
                for j in range(cj - reach, cj + reach + 1):
                    if outline_distance(self.point(i, j), r) < keep:
                        blocked.add((i, j))
        return blocked

    def line_free(self, a, b, blocked):
        n = max(1, int(math.dist(a, b) / 0.1))
        for k in range(n + 1):
            p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            c = self.cell(p)
            if not self.static_ok.get(c, False) or c in blocked:
                return False
        return True

    def plan(self, start, goal, blocked):
        """Return a list of points from start to goal, or None."""
        s, g = self.cell(start), self.cell(goal)
        free = lambda c: self.static_ok.get(c, False) and c not in blocked or c == s   # noqa: E731
        if not free(g):
            return None
        open_set = [(0.0, s)]
        came, cost = {s: None}, {s: 0.0}
        while open_set:
            _, c = heapq.heappop(open_set)
            if c == g:
                break
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    n = (c[0] + di, c[1] + dj)
                    if (di == 0 and dj == 0) or not free(n):
                        continue
                    if di and dj and not (free((c[0] + di, c[1])) and free((c[0], c[1] + dj))):
                        continue                             # no cutting of corners
                    new = cost[c] + math.hypot(di, dj)
                    if n not in cost or new < cost[n]:
                        cost[n] = new
                        came[n] = c
                        heapq.heappush(open_set, (new + math.dist(self.point(*n), goal) / CELL, n))
        if g not in came:
            return None
        cells = []
        c = g
        while c is not None:
            cells.append(self.point(*c))
            c = came[c]
        cells.reverse()
        cells[0] = start
        # shortcut: from each point to the farthest point that a straight line reaches
        path, k = [cells[0]], 0
        while k < len(cells) - 1:
            far = len(cells) - 1
            while far > k + 1 and not self.line_free(cells[k], cells[far], blocked):
                far -= 1
            path.append(cells[far])
            k = far
        return path

    def random_goal(self, rng, start, robots, blocked, tries=60):
        for _ in range(tries):
            p = (rng.uniform(self.x0, self.x1), rng.uniform(self.y0, self.y1))
            c = self.cell(p)
            if (self.static_ok.get(c, False) and c not in blocked and math.dist(p, start) >= 5.0
                    and self.cmap.at(*p) >= 0.9 and distance_to_robots(p, robots) > 2.5):
                path = self.plan(start, p, blocked)
                if path is not None:
                    return p, path
        return None, None


class Roamer:

    def __init__(self, args):
        self.args = args
        self.rng = random.Random(args.seed)
        self.node = rclpy.create_node(f'person_roamer_{args.name}',
                                      parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.robots, self.states = {}, {}
        for rid in ('forklift_1', 'forklift_2'):
            self.node.create_subscription(RobotStatus, f'/{rid}/fleet/robot_status',
                                          self.on_status, 10)
        self.cli = self.node.create_client(SetEntityPose, '/world/warehouse/set_pose')
        self.pending, self.sent = None, 0.0
        suffix = '' if args.world == 'default' else f'_{args.world}'
        cmap = ClearanceMap.from_yaml(os.path.join(
            get_package_share_directory('forklift_navigation'), 'maps',
            f'warehouse{suffix}.yaml'))
        mission = load_mission(args.mission_file or default_mission_path())
        places = [(p.x, p.y) for p in mission.pickups.values()] + [
            (d.pose.x, d.pose.y) for d in mission.destinations.values()]
        self.planner = Planner(cmap, places)
        self.pos = self.start_position()
        self.yaw = 0.0
        self.path, self.goal = [], None
        self.state, self.blocked_since, self.rest_until = 'rest', None, 0.0
        # Squeeze mode: a person who finds no way for `--give-up` s walks closer to the (stopped)
        # forklifts for a while, as a real one does in a narrow place. Without it, a person in a
        # pocket at the wall (a rack, a forklift 1.6 m away) waited 500 s and the forklift that
        # waited for the person stood still with it (racks, 2026-12-18).
        self.squeeze_until, self.no_goal_since = 0.0, None
        self.goals = 0
        self.log = None
        if args.log:
            self.log = csv.writer(open(args.log, 'w', newline='', encoding='utf-8'))
            self.log.writerow(['t', 'px', 'py', 'state', 'distance', 'r1x', 'r1y', 'r1yaw',
                               'r1state', 'r2x', 'r2y', 'r2yaw', 'r2state'])

    def start_position(self):
        """Return a free place, far from the homes (the robots start there)."""
        homes = [(-6.0, 0.0), (5.0, 0.0)]
        while True:
            p = (self.rng.uniform(self.planner.x0, self.planner.x1),
                 self.rng.uniform(self.planner.y0, self.planner.y1))
            if (self.planner.static_ok.get(self.planner.cell(p), False)
                    and self.planner.cmap.at(*p) >= 0.9 and min(math.dist(p, h) for h in homes) > 4):
                return p

    def on_status(self, msg):
        self.robots[msg.robot_id] = (msg.x, msg.y, msg.yaw)
        self.states[msg.robot_id] = msg.state

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def robot_list(self):
        return list(self.robots.values())

    def keep(self):
        """Return the distance (m) to keep from a forklift outline when it plans."""
        return 0.35 if time.time() < self.squeeze_until else self.args.keep

    def stop_distance(self):
        """Return the distance (m) to a forklift that stops the person on the route."""
        return 0.3 if time.time() < self.squeeze_until else self.args.stop

    def new_goal(self):
        blocked = self.planner.blocked_cells(self.robot_list(), self.keep())
        self.goal, path = self.planner.random_goal(self.rng, self.pos, self.robot_list(), blocked)
        if self.goal is None:
            self.state = 'wait'
            return
        self.path = path[1:]
        self.goals += 1
        self.state = 'walk'
        self.node.get_logger().info(
            f'goal {self.goals}: ({self.goal[0]:.1f}, {self.goal[1]:.1f}), {len(self.path)} points')

    def replan(self):
        blocked = self.planner.blocked_cells(self.robot_list(), self.keep())
        path = self.planner.plan(self.pos, self.goal, blocked)
        if path is None:
            return False
        self.path = path[1:]
        return True

    def route_blocked(self):
        """Return True if the next 1.6 m of the route come near to a forklift."""
        robots = self.robot_list()
        if not robots:
            return False
        left, p = 1.6, self.pos
        for q in self.path:
            n = max(1, int(math.dist(p, q) / 0.2))
            for k in range(1, n + 1):
                x = (p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n)
                if distance_to_robots(x, robots) < self.stop_distance():
                    return True
                left -= math.dist(p, q) / n
                if left <= 0:
                    return False
            p = q
        return False

    def move(self):
        if self.pending is not None and not self.pending.done():
            if time.time() - self.sent < 1.0:
                return
            self.pending.cancel()
        req = SetEntityPose.Request()
        req.entity = Entity(name=self.args.name, type=Entity.MODEL)
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y = self.pos
        req.pose.orientation.z, req.pose.orientation.w = (math.sin(self.yaw / 2),
                                                          math.cos(self.yaw / 2))
        self.pending, self.sent = self.cli.call_async(req), time.time()

    def retreat(self, dt):
        """Step away from the forklifts (the direction that makes the distance longest)."""
        self.state = 'retreat'
        robots = self.robot_list()
        here = distance_to_robots(self.pos, robots)
        best, best_d = None, here + 0.02
        for k in range(24):
            a = 2 * math.pi * k / 24
            q = (self.pos[0] + 0.3 * math.cos(a), self.pos[1] + 0.3 * math.sin(a))
            if not self.planner.static_ok.get(self.planner.cell(q), False):
                continue
            d = distance_to_robots(q, robots)
            if d > best_d:
                best, best_d = (q, a), d
        if best is None:
            # Boxed in (no step makes the distance longer: a wall or a rack behind the person, the
            # forklifts in front). A real person would step sideways along the outline and walk
            # around. Without this, the person stood 0.3 m in front of the carried load for 460 s
            # and the formation could not go on (carry, run 8 of 2026-12-18).
            best, best_d = None, here - 0.03
            for k in range(24):
                a = 2 * math.pi * k / 24
                q = (self.pos[0] + 0.3 * math.cos(a), self.pos[1] + 0.3 * math.sin(a))
                if not self.planner.static_ok.get(self.planner.cell(q), False):
                    continue
                d = distance_to_robots(q, robots)
                if d > best_d:
                    best, best_d = (q, a), d
        if best is None:
            return                              # really boxed in: it waits
        q, a = best
        turn = math.atan2(math.sin(a - self.yaw), math.cos(a - self.yaw))
        self.yaw += max(-4.0 * dt, min(4.0 * dt, turn))
        k = min(1.0, self.args.speed * dt / 0.3)
        self.pos = (self.pos[0] + k * (q[0] - self.pos[0]), self.pos[1] + k * (q[1] - self.pos[1]))

    def step(self, dt):
        wall = time.time()
        if self.state == 'rest':
            if wall >= self.rest_until:
                self.new_goal()
            return
        if self.state == 'wait' and self.goal is None:
            self.no_goal_since = self.no_goal_since or wall
            if wall - self.no_goal_since > self.args.give_up:
                self.squeeze_until = wall + 30.0          # no goal reachable: squeeze past
                self.no_goal_since = None
            self.new_goal()
            return
        self.no_goal_since = None
        robots = self.robot_list()
        if robots and distance_to_robots(self.pos, robots) < self.stop_distance():
            self.retreat(dt)                    # a forklift came close: step away from it
            return
        if self.state == 'retreat':             # far enough: the old goal, if there is a way
            if self.goal is None or not self.replan():
                self.goal, self.path = None, []
                self.state, self.rest_until = 'rest', wall
                return
            self.state = 'walk'
        if not self.path:                       # at the goal
            self.state, self.rest_until = 'rest', wall + self.rng.uniform(1.0, 3.0)
            self.goal = None
            return
        if self.route_blocked():
            self.blocked_since = self.blocked_since or wall
            self.state = 'wait'
            waited = wall - self.blocked_since
            if waited > self.args.give_up:
                self.squeeze_until = wall + 30.0          # no way around: squeeze past
                self.blocked_since, self.goal, self.path = None, None, []
                self.state = 'rest'
                self.rest_until = wall
            elif waited > self.args.patience and int(waited * 2) % 2 == 0:
                self.replan()                   # around the forklifts, if there is a way
            return
        self.blocked_since = None
        self.state = 'walk'
        goal = self.path[0]
        heading = math.atan2(goal[1] - self.pos[1], goal[0] - self.pos[0])
        turn = math.atan2(math.sin(heading - self.yaw), math.cos(heading - self.yaw))
        self.yaw += max(-4.0 * dt, min(4.0 * dt, turn))
        if abs(turn) > 1.2:
            return                               # first turn, then walk
        d = math.dist(self.pos, goal)
        if d < 0.1:
            self.path.pop(0)
            return
        k = min(1.0, self.args.speed * dt / d)
        self.pos = (self.pos[0] + k * (goal[0] - self.pos[0]),
                    self.pos[1] + k * (goal[1] - self.pos[1]))

    def run(self):
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn('waiting for /world/warehouse/set_pose (ros_gz_bridge)')
        # The robots already drive when the person appears: wait for both positions and appear
        # far from them (a person that appears 0.2 m from a moving forklift is no test).
        waited = self.now()
        while len(self.robots) < 2 and self.now() - waited < 15.0 and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for _ in range(500):
            if distance_to_robots(self.pos, self.robot_list()) >= 4.0:
                break
            self.pos = self.start_position()
        spawn(*self.pos, name=self.args.name)
        self.node.get_logger().info(f'the person roams (seed {self.args.seed})')
        last, logged = self.now(), 0.0
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.02)
            now = self.now()
            dt = now - last
            if dt < 0.05:
                continue
            last = now
            self.step(min(dt, 0.2))
            self.move()
            if self.log and now - logged >= 0.1:
                logged = now
                r1, r2 = self.robots.get('forklift_1', (0, 0, 0)), self.robots.get(
                    'forklift_2', (0, 0, 0))
                dist = distance_to_robots(self.pos, self.robot_list())
                self.log.writerow([f'{now:.2f}', f'{self.pos[0]:.3f}', f'{self.pos[1]:.3f}',
                                   self.state, f'{dist:.2f}', *[f'{v:.3f}' for v in r1],
                                   self.states.get('forklift_1', ''), *[f'{v:.3f}' for v in r2],
                                   self.states.get('forklift_2', '')])


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--speed', type=float, default=1.0, help='m/s')
    p.add_argument('--name', default=PERSON, help='name of the model (one for each person)')
    p.add_argument('--keep', type=float, default=0.8, help='m from a forklift outline in the plan')
    p.add_argument('--stop', type=float, default=0.7, help='m: a forklift this near on the route')
    p.add_argument('--patience', type=float, default=3.0, help='s before a new route')
    p.add_argument('--give-up', type=float, default=15.0, help='s before a new goal')
    p.add_argument('--seed', type=int, default=int(time.time()) % 100000)
    p.add_argument('--world', default='default',
                   help='default | open | columns | big | ...: maps/warehouse_<name>.yaml')
    p.add_argument('--mission-file', default='',
                   help='mission file with the places where a pallet may stand (default: base)')
    p.add_argument('--log', default='', help='CSV file for the analysis')
    args = p.parse_args()
    rclpy.init()
    roamer = Roamer(args)
    try:
        roamer.run()
    except KeyboardInterrupt:
        pass
    finally:
        remove(args.name)


if __name__ == '__main__':
    main()
