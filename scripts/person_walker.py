#!/usr/bin/env python3
"""
A person who walks to and fro in the Gazebo hall and waits for the forklifts (test prop).

The person is ONE static model: a block figure (legs, trunk, arms and head are boxes). The same
rendered body is what the viewer sees and what the LiDAR of the robots senses (the LiDAR of
Gazebo senses what is rendered, not collision shapes), thus nothing can drift apart. This node
moves the model with the Gazebo pose service (through ros_gz_bridge) at 20 Hz. It is a prop for
the tests of the person layer, never robot code.

The person walks from A to B and back at `--speed` m/s, rests `--rest` s (1 to 2 s) at each end
and turns, and stops if a forklift (its body, forks and the way in front of it) is in
front. It never walks through a forklift and it never gives up its way: it waits as long as it
must (the coordinator makes the forklift go away at once). Only after `--give-up` s of waiting it
turns round (a safeguard of the test).
`--log file.csv` records the positions of the person and of the robots (10 Hz) for the analysis
of scripts/person_test.py.
Start: source scripts/env.sh; python3 scripts/person_walker.py   (the simulation must run, with
ros_gz_bridge for /world/warehouse/set_pose).
"""

import argparse
import csv
import math
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from forklift_fleet.pullover import ClearanceMap
from forklift_interfaces.msg import RobotStatus
from geometry_msgs.msg import Pose
import rclpy
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose

PERSON = 'person_block'
AXIS = (-0.8, -0.4, 0.0, 0.4, 0.8, 1.2, 1.6, 2.0)      # points on the axis of a forklift: body, forks


def box(name, size, pose, color):
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry><box><size>{size}</size></box>'
            f'</geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse>'
            '</material></visual>')


def person_sdf(x, y, name=PERSON):
    """Return a block figure 1.65 m high. The legs are 0.18 m thick: one cluster in the LiDAR plane."""
    jeans, shirt, skin = '0.1 0.2 0.6 1', '0.9 0.45 0.05 1', '0.95 0.8 0.2 1'
    parts = [box('leg_l', '0.18 0.18 0.8', '0 0.10 0.4 0 0 0', jeans),
             box('leg_r', '0.18 0.18 0.8', '0 -0.10 0.4 0 0 0', jeans),
             box('trunk', '0.24 0.42 0.6', '0 0 1.1 0 0 0', shirt),
             box('arm_l', '0.12 0.12 0.6', '0 0.27 1.1 0 0 0', skin),
             box('arm_r', '0.12 0.12 0.6', '0 -0.27 1.1 0 0 0', skin),
             box('head', '0.24 0.24 0.24', '0 0 1.53 0 0 0', skin)]
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 0'
            '</pose><link name="l"><collision name="c"><pose>0 0 0.85 0 0 0</pose><geometry>'
            '<cylinder><radius>0.25</radius><length>1.7</length></cylinder></geometry></collision>'
            + ''.join(parts) + '</link></model></sdf>')


def spawn(x, y, name=PERSON):
    subprocess.run(['gz', 'service', '-s', '/world/warehouse/create', '--reqtype',
                    'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                    '--req', f"sdf: '{person_sdf(x, y, name)}'"], capture_output=True, text=True,
                   check=False)


def remove(name=PERSON):
    subprocess.run(['gz', 'service', '-s', '/world/warehouse/remove', '--reqtype',
                    'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                    '--req', f'name: "{name}" type: MODEL'], capture_output=True, check=False)


def axis_points(robot):
    x, y, yaw = robot[:3]
    return [(x + d * math.cos(yaw), y + d * math.sin(yaw)) for d in AXIS]


def forklift_blocks(person, heading, robots, ahead=1.0, side=1.0):
    """Return True if a forklift (body and forks) is in front of the person."""
    px, py = person
    for robot in robots:
        for qx, qy in axis_points(robot):
            dx, dy = qx - px, qy - py
            along = dx * math.cos(heading) + dy * math.sin(heading)
            lateral = -dx * math.sin(heading) + dy * math.cos(heading)
            if -0.3 < along < ahead + 0.6 and abs(lateral) < side:
                return True
    return False


def rect_distance(p, x0, x1, y0, y1):
    return math.hypot(max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1))


def outline_distance(person, robot):
    """Return the distance (m) from the person (centre) to the outline of a forklift."""
    x, y, yaw = robot[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = person[0] - x, person[1] - y
    p = (c * dx + s * dy, -s * dx + c * dy)               # in the frame of the robot
    return min(rect_distance(p, -0.6, 0.4, -0.5, 0.5),      # body and mast
               rect_distance(p, 0.4, 1.45, 0.15, 0.25),     # left fork
               rect_distance(p, 0.4, 1.45, -0.25, -0.15))   # right fork


def distance_to_robots(person, robots):
    """Return the shortest distance (m) from the person (centre) to a forklift outline."""
    return min([outline_distance(person, r) for r in robots] or [99.0])


class Walker:

    def __init__(self, args):
        self.args = args
        self.a, self.b = (args.ax, args.ay), (args.bx, args.by)
        self.node = rclpy.create_node('person_walker',
                                      parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.robots, self.states = {}, {}
        for rid in ('forklift_1', 'forklift_2'):
            self.node.create_subscription(RobotStatus, f'/{rid}/fleet/robot_status',
                                          self.on_status, 10)
        self.cli = self.node.create_client(SetEntityPose, '/world/warehouse/set_pose')
        self.pending, self.sent = None, 0.0
        self.pos = ((self.a[0] + self.b[0]) / 2, (self.a[1] + self.b[1]) / 2)   # the middle
        self.yaw = 0.0
        self.target = self.b
        self.blocked_since = None
        self.rest_until = 0.0
        self.state = 'walk'
        self.log = None
        if args.log:
            self.log = csv.writer(open(args.log, 'w', newline='', encoding='utf-8'))
            self.log.writerow(['t', 'px', 'py', 'state', 'distance', 'r1x', 'r1y', 'r1yaw',
                               'r1state', 'r2x', 'r2y', 'r2yaw', 'r2state'])

    def on_status(self, msg):
        self.robots[msg.robot_id] = (msg.x, msg.y, msg.yaw)
        self.states[msg.robot_id] = msg.state

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def move(self):
        if self.pending is not None and not self.pending.done():
            if time.time() - self.sent < 1.0:
                return
            self.pending.cancel()                      # a lost request: send a new one
        req = SetEntityPose.Request()
        req.entity = Entity(name=PERSON, type=Entity.MODEL)
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y = self.pos
        req.pose.orientation.z, req.pose.orientation.w = (math.sin(self.yaw / 2),
                                                          math.cos(self.yaw / 2))
        self.pending, self.sent = self.cli.call_async(req), time.time()

    def step(self, dt):
        if time.time() < self.rest_until:
            self.state = 'rest'
            return
        goal = self.target
        heading = math.atan2(goal[1] - self.pos[1], goal[0] - self.pos[0])
        # turn smoothly (at most 3 rad/s)
        turn = math.atan2(math.sin(heading - self.yaw), math.cos(heading - self.yaw))
        self.yaw += max(-3.0 * dt, min(3.0 * dt, turn))
        robots = list(self.robots.values())
        if forklift_blocks(self.pos, self.yaw, robots):
            self.blocked_since = self.blocked_since or time.time()
            self.state = 'wait'
            if time.time() - self.blocked_since > self.args.give_up:
                self.blocked_since = None             # a safeguard: the other way
                self.target = self.a if self.target == self.b else self.b
                self.state = 'turn'
            return
        self.blocked_since = None
        self.state = 'walk'
        if abs(turn) > 1.0:
            return                                     # first turn, then walk
        d = math.dist(self.pos, goal)
        if d < 0.15:
            self.target = self.a if self.target == self.b else self.b
            self.rest_until = time.time() + self.args.rest
            return
        k = min(1.0, self.args.speed * dt / d)
        self.pos = (self.pos[0] + k * (goal[0] - self.pos[0]),
                    self.pos[1] + k * (goal[1] - self.pos[1]))

    def run(self):
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn('waiting for /world/warehouse/set_pose (ros_gz_bridge)')
        if not self.args.ghost:
            spawn(*self.pos)
        self.node.get_logger().info('the person walks' if not self.args.ghost
                                    else 'no person (ghost): only the log')
        last = self.now()
        logged = 0.0
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.02)
            now = self.now()
            dt = now - last
            if dt < 0.05:
                continue
            last = now
            if not self.args.ghost:
                self.step(min(dt, 0.2))
                self.move()
            else:
                self.pos = (-50.0, -50.0)
            if self.log and now - logged >= 0.1:
                logged = now
                r1, r2 = self.robots.get('forklift_1', (0, 0, 0)), self.robots.get(
                    'forklift_2', (0, 0, 0))
                dist = distance_to_robots(self.pos, list(self.robots.values()))
                self.log.writerow([f'{now:.2f}', f'{self.pos[0]:.3f}', f'{self.pos[1]:.3f}',
                                   self.state, f'{dist:.2f}', *[f'{v:.3f}' for v in r1],
                                   self.states.get('forklift_1', ''), *[f'{v:.3f}' for v in r2],
                                   self.states.get('forklift_2', '')])


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--speed', type=float, default=0.8, help='m/s')
    p.add_argument('--give-up', type=float, default=20.0, help='s of waiting before it turns round')
    p.add_argument('--rest', type=float, default=2.0, help='s of rest at each end')
    p.add_argument('--ax', type=float, default=-7.0)
    p.add_argument('--ay', type=float, default=0.8)
    p.add_argument('--bx', type=float, default=6.0)
    p.add_argument('--by', type=float, default=0.8)
    p.add_argument('--log', default='', help='CSV file for the analysis')
    p.add_argument('--ghost', action='store_true',
                   help='no person: only the log of the robots (a baseline for the analysis)')
    args = p.parse_args()
    # the ends of the line must be free in the static map (the east end at 7.5 m was inside
    # the east rack)
    cmap = ClearanceMap.from_yaml(os.path.join(
        get_package_share_directory('forklift_navigation'), 'maps', 'warehouse.yaml'))
    for name, end in (('A', (args.ax, args.ay)), ('B', (args.bx, args.by))):
        if cmap.at(*end) < 0.6:
            raise SystemExit(f'end {name} {end} is not free in the map '
                             f'(clearance {cmap.at(*end):.2f} m): choose another end')
    rclpy.init()
    walker = Walker(args)
    try:
        walker.run()
    except KeyboardInterrupt:
        pass
    finally:
        if not args.ghost:
            remove()


if __name__ == '__main__':
    main()
