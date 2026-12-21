"""
Fleet coordinator for the shared warehouse mission.

The coordinator gives the tasks to the forklifts and solves the conflicts between them.
It never sends commands to motors or simulator entities.

Protocol (all ROS 2, for each robot <id> = its namespace):
  robot -> coordinator  /<id>/fleet/robot_status (RobotStatus, 2 Hz heartbeat)
                        RunMission feedback / result (task progress, completion)
  coordinator -> robot  /<id>/mission/run  RunMission{box_ids: [box], skip_return_home}
                        = task offer; goal accepted = acknowledgement, rejected = refusal
                        /<id>/mission/pause, /<id>/mission/resume (yield / resume)
                        /<id>/navigate_to_pose (go home / waiting location), /<id>/backup
  shared                /fleet/status (FleetStatus, latched: tasks, robots, reservations)
                        /fleet/conflicts (ConflictEvent), /fleet/claim_task (ClaimTask)
                        /fleet/run (RunMission action: run the fleet mission)

Each cycle (2 Hz) does these steps in sequence:
  1. availability (heartbeats)
  2. task tracking (only pickups and placements that the robot verified)
  3. zone reservations
  4. conflict detection and resolution
  5. allocation and dispatch
  6. completion (all robots are at home).
All inputs are the estimates of the robots.
"""

import datetime
import itertools
import json
import math
import os
import signal

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from forklift_fleet.allocator import (AllocatorConfig, plan, RobotView, straight_route,
                                      TaskView, unassignable)
from forklift_fleet.conflicts import (build_zones, Contender, DeadlockMonitor, disc_points,
                                      in_zone, PairArbiter, path_conflict, reroute_verdict,
                                      ReservationTable, task_zones)
from forklift_fleet.humans import HumanTracker, predicted_way
from forklift_fleet.pullover import (ClearanceMap, escape_move, find_pullover, segment_distance,
                                     StallTimer)
from forklift_fleet.registry import (ACTIVE, ASSIGNED, AVAILABLE, DELIVERED,
                                     DELIVERY_IN_PROGRESS, PICKED_UP, PICKUP_IN_PROGRESS,
                                     RESERVED, TaskRegistry, TransitionError)
from forklift_interfaces.action import RunMission
from forklift_interfaces.msg import (ConflictEvent, FleetStatus, Reservation, RobotStatus,
                                     TaskState)
from forklift_interfaces.srv import ClaimTask
from forklift_task_manager.mission_config import default_mission_path, load_mission
from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

STATUS_SUCCEEDED = 4
MOVING_STATES = ('NAVIGATING_TO_PICKUP', 'NAVIGATING_TO_DESTINATION', 'RETURNING')


class Robot:
    """Data and command handles of one forklift in the coordinator."""

    def __init__(self, node, robot_id, home):
        self.id, self.home = robot_id, home
        self.status = None
        self.heartbeat = None
        self.available = False
        self.benched_until = 0.0
        self.failures = 0
        self.lost = False
        self.mission = None             # (task_id, goal handle) of the RunMission that runs
        self.dispatching = False
        # (purpose, target, goal handle) navigation goal of the coordinator
        self.nav = None
        self.nav_resend = None          # (purpose, target) to send again after a yield
        self.yields = set()             # conflict ids for which this robot yields
        self.paused = False
        self.pullover_next = 0.0        # no new pull-over before this time (no thrashing)
        self.human_seen = 0.0           # when a person was last near this robot
        self.human_since = 0.0          # when the robot stopped for the people of this meeting
        self.human_backups = 0          # backups for a person in this meeting (one is enough)
        self.stall = StallTimer()       # s of navigating without moving (pauses do not count)
        self.escape_until = 0.0         # end of the straight move that gives room to turn
        self.home_failures = 0          # home navigations that were not successful
        ns = f'/{robot_id}'
        self.run = ActionClient(node, RunMission, f'{ns}/mission/run')
        self.nav_client = ActionClient(node, NavigateToPose, f'{ns}/navigate_to_pose')
        self.backup = ActionClient(node, BackUp, f'{ns}/backup')
        self.drive = ActionClient(node, DriveOnHeading, f'{ns}/drive_on_heading')
        self.pause_cli = node.create_client(Trigger, f'{ns}/mission/pause')
        self.resume_cli = node.create_client(Trigger, f'{ns}/mission/resume')

    @property
    def pose(self):
        s = self.status
        return (s.x, s.y) if s is not None else None

    def at(self, target, tol=0.6):
        return self.pose is not None and math.dist(self.pose, target[:2]) <= tol


class Conflict:

    def __init__(self, cid, kind, priority, yielder, resource, now, rule, monitor):
        self.id, self.kind, self.priority, self.yielder = cid, kind, priority, yielder
        self.resource, self.start, self.rule, self.monitor = resource, now, rule, monitor
        self.status = 'ACTIVE'
        self.flipped = self.backed_up = self.moved_away = False
        self.resolution = f'{yielder} waits; {priority} has right of way ({rule})'
        self.recovery = ''
        self.applied = False            # the yield is in effect
        self.gate = False               # a robot that waits or goes around a zone (gate_paths)
        self.mode = ''                  # of a gate: 'wait', 'reroute' (tries) or 'rerouted' (done)
        self.reroute_started = 0.0
        self.yielder_path = []          # the planned path of the yielding robot when it stopped


class Coordinator(Node):

    def __init__(self):
        super().__init__('fleet_coordinator')

        def p(name, default):
            return self.declare_parameter(name, default).value
        self.mission_cfg = load_mission(p('mission_file', '') or default_mission_path())
        ids = list(p('robots', ['forklift_1', 'forklift_2']))
        self.cfg = {k: p(k, d) for k, d in (
            ('heartbeat_timeout', 5.0), ('ack_timeout', 8.0), ('ack_retries', 2),
            ('comm_cooldown', 30.0), ('max_task_attempts', 2), ('mission_timeout', 3000.0),
            ('zone_radius', 2.0), ('body_reach', 1.4), ('reservation_ttl', 20.0),
            ('zone_approach_margin', 3.5),
            ('path_clearance', 2.2), ('path_lookahead', 5.0),
            ('conflict_check_distance', 9.0), ('resume_distance', 3.0),
            ('deadlock_timeout', 8.0), ('deadlock_window', 6.0),
            ('deadlock_min_progress', 0.2), ('backoff_distance', 1.0),
            ('escalate_after', 180.0), ('rear_conflict_range', 3.0),
            ('rear_wait_before_move', 8.0), ('home_tolerance', 0.25),
            ('home_attempts', 3), ('home_budget', 90.0), ('start_grace', 20.0),
            ('failure_cooldown', 10.0),
            ('priority_hold', 8.0),
            ('pullover_clearance', 1.8), ('pullover_corridor', 3.2),
            ('pullover_max_distance', 14.0),
            ('home_wait_radius', 8.0), ('pullover_cooldown', 5.0),
            ('humans', True), ('human_radius', 2.5), ('human_clear_time', 1.5),
            ('human_horizon', 6.0), ('human_way_clear', 1.6), ('human_corridor', 2.2),
            ('human_reach', 2.2), ('human_cooldown', 1.0), ('human_home_clear', 2.6),
            ('human_trail', 20.0), ('human_stand_memory', 15.0), ('human_close_memory', 3.0),
            ('human_backup', 1.0), ('human_backup_speed', 0.4), ('human_swing', 1.8),
            ('human_patience', 4.0), ('human_pullover_max', 8.0),
            ('pullover_turn_cost', 0.0),
            ('joint_leader', ''),
            ('turn_clear', 1.7), ('escape_after', 8.0), ('escape_speed', 0.2),
            ('escape_max', 3.0),
            ('human_soft', True), ('human_hard', 1.5),
            ('human_place_exclusion', 1.2),
            ('reroute_timeout', 6.0), ('keepout_spacing', 0.2), ('keepout_margin', 0.3),
            ('reroute_stop_distance', 2.2))}
        # A robot that must give way tries a route around the zone first (the zone is a keep-out
        # area in its costmaps) and waits only if Nav2 finds none. false = it always waits.
        self.reroute = p('reroute', True)
        # A robot that is in the way of another robot goes to a free place beside the way (the
        # static map gives it), it does not wait there. false = it waits where it stands.
        self.pullover_map = None
        if p('pullover', True):
            try:
                self.pullover_map = ClearanceMap.from_yaml(
                    p('map_yaml', '') or os.path.join(
                        get_package_share_directory('forklift_navigation'), 'maps',
                        'warehouse.yaml'))
            except Exception as e:                 # without the map the robot waits as before
                self.get_logger().warn(f'no pull-over spots: {e}')
        self.alloc_cfg = AllocatorConfig(**{k: float(p(k, getattr(AllocatorConfig(), k)))
                                            for k in AllocatorConfig.__dataclass_fields__})
        # Capabilities of each robot type (the allocator compares the robots in seconds and checks
        # the mass and the lift height). 1e9 = no limit. Values: fleet.yaml.
        self.caps = {rid: {'speed': float(p(f'speed.{rid}', 0.0)),
                           'handling_time': float(p(f'handling_time.{rid}', 0.0)),
                           'max_load_kg': float(p(f'max_load_kg.{rid}', 1e9)),
                           'max_lift': float(p(f'max_lift_height.{rid}', 1e9))} for rid in ids}
        self.lift_margin = float(p('lift_margin', 0.12))
        self.robots = {}
        for rid in ids:
            home = p(f'home.{rid}', [0.0, 0.0, 0.0])
            self.robots[rid] = Robot(self, rid, tuple(float(v) for v in home))
        self.autostart = p('autostart', False)
        self.record_dir = os.path.expanduser(p('record_dir', '~/.ros/forklift_missions'))

        self.registry = None
        self.fleet_started = 0.0
        self.reservations = ReservationTable(self.cfg['reservation_ttl'])
        self.arbiter = PairArbiter(self.cfg['priority_hold'])   # one stable decision per pair
        self._waits_logged = set()      # (task, robot, other task) of the waits that were reported
        self.conflicts = {}
        self.conflict_count = 0
        self.events = []
        self.fleet_state = 'IDLE'
        self.failure_reason = ''
        self._tick = Future()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_subs = {rid: self.create_subscription(
            RobotStatus, f'/{rid}/fleet/robot_status', self._on_status, 10) for rid in ids}
        # People that the robots see (fleet_agent: person-sized clusters of the LiDAR scan).
        self.tracker = HumanTracker(stand_memory=self.cfg['human_stand_memory'])
        self.human_subs = [self.create_subscription(
            PoseArray, f'/{rid}/fleet/humans',
            lambda msg, rid=rid: self._on_humans(msg, rid), 10) for rid in ids]
        self.create_timer(10.0, self._status_watchdog)
        self.status_pub = self.create_publisher(FleetStatus, '/fleet/status', latched)
        self.conflict_pub = self.create_publisher(ConflictEvent, '/fleet/conflicts', 10)
        self.create_service(ClaimTask, '/fleet/claim_task', self._on_claim)
        self.keepout_pubs = {rid: self.create_publisher(PointCloud2, f'/{rid}/fleet/keepout', 10)
                             for rid in ids}
        self.create_timer(0.5, self.publish_keepouts)
        ActionServer(self, RunMission, '/fleet/run', execute_callback=self._on_run,
                     goal_callback=lambda _g: (GoalResponse.REJECT
                                               if self.fleet_state == 'RUNNING'
                                               else GoalResponse.ACCEPT),
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(0.05, self._on_tick)
        self.create_timer(1.0, self.publish_status)
        if self.autostart:
            self._auto = self.create_timer(2.0, self._start_once)
        self.zones = self._zones()
        self.get_logger().info(f'fleet coordinator ready: robots {", ".join(ids)}; '
                               f'{len(self.mission_cfg.boxes)} boxes; action /fleet/run')

    # ------------------------------------------------------------------ plumbing

    def _on_tick(self):
        fut, self._tick = self._tick, Future()
        fut.set_result(True)

    async def tick(self):
        await self._tick

    async def sleep(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            await self.tick()

    async def wait(self, future, timeout):
        end = self.now() + timeout
        while not future.done() and self.now() < end:
            await self.tick()
        return future.result() if future.done() else None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _start_once(self):
        self._auto.cancel()
        if self.fleet_state != 'RUNNING':
            self.executor.create_task(self.run_fleet([], None))

    def _status_watchdog(self):
        """Subscribe again to robots that sent no data (one time, a DDS match did not occur)."""
        for rid, r in self.robots.items():
            if r.heartbeat is None:
                self.get_logger().warn(f'no status from {rid} yet: re-subscribing')
                self.destroy_subscription(self.status_subs[rid])
                self.status_subs[rid] = self.create_subscription(
                    RobotStatus, f'/{rid}/fleet/robot_status', self._on_status, 10)

    def _on_humans(self, msg, rid=None):
        found = [(p.position.x, p.position.y) for p in msg.poses]
        self.tracker.update(self.now(), found)
        r = self.robots.get(rid)
        if r is not None and r.pose is not None and r.status is not None:
            # a robot that looks at the place of a remembered person and sees nobody there
            # (not through another robot: it hides the person)
            blockers = [(o.pose[0] + d * math.cos(o.status.yaw),
                         o.pose[1] + d * math.sin(o.status.yaw), 0.6)
                        for o in self.robots.values()
                        if o is not r and o.pose is not None and o.status is not None
                        for d in (-0.6, 0.0, 0.6, 1.2)]
            self.tracker.see((r.pose[0], r.pose[1], r.status.yaw), found, blockers)

    def _on_status(self, msg):
        r = self.robots.get(msg.robot_id)
        if r is not None:
            r.status, r.heartbeat = msg, self.now()

    def _zones(self):
        """Place id -> (x, y, radius): around the point between its staging pose and its load."""
        m = self.mission_cfg
        places = {pid: ((m.staging_pose(pose).x, m.staging_pose(pose).y), (pose.x, pose.y))
                  for pid, pose in m.pickups.items()}
        places.update({did: ((m.staging_pose(d.pose).x, m.staging_pose(d.pose).y),
                             (d.pose.x, d.pose.y)) for did, d in m.destinations.items()})
        z, self.zone_alias = build_zones(places, self.cfg['zone_radius'])
        for rid, r in self.robots.items():
            z[f'HOME_{rid}'] = (r.home[0], r.home[1], 1.5)
        return z

    def event(self, text, warn=False):
        self.events.append((round(self.now(), 1), text))
        if warn:                       # one call site for each severity (rclpy requirement)
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    # ------------------------------------------------------------------ claims

    def _on_claim(self, req, res):
        if self.registry is None:
            res.granted, res.reason = False, 'no fleet mission running'
            return res
        r = self.robots.get(req.robot_id)
        if r is None or not r.available:
            res.granted, res.reason = False, f'{req.robot_id} is not an available robot'
            return res
        granted, t, reason = self.registry.claim(req.box_id, req.robot_id)
        res.granted, res.reason = granted, reason
        if t is not None:
            res.task_id, res.assignment_id, res.owner = t.task_id, t.assignment_id, t.owner
        self.event(f'claim {req.box_id} by {req.robot_id}: '
                   f'{"granted" if granted else "refused"} ({reason})', warn=not granted)
        if not granted and t is not None and t.owner and t.owner != req.robot_id:
            self.report_conflict('TASK_CLAIM', [t.owner, req.robot_id], t.box_id, t.owner,
                                 req.robot_id, 'authoritative registry: one owner per box',
                                 'RESOLVED', True)
        if granted and not r.mission and not r.dispatching:
            self.executor.create_task(self.dispatch(r, t, claimed=True))
        return res

    # ------------------------------------------------------------------ main loop

    async def _on_run(self, goal_handle):
        return await self.run_fleet(list(goal_handle.request.box_ids), goal_handle)

    async def run_fleet(self, box_ids, goal_handle):
        m = self.mission_cfg
        boxes = [b for b in m.boxes if not box_ids or b.box_id in box_ids]
        # One task for each leg. A box with a transfer station (`via`) has two legs: the
        # second one starts when the first robot has put the load at the station.
        legs = [(b.box_id, leg.pickup_id, leg.destination_id, leg.index, leg.count)
                for b in boxes for leg in m.legs(b.box_id)]
        self.registry = TaskRegistry(legs, self.cfg['max_task_attempts'], clock=self.now)
        self.fleet_state, self.failure_reason = 'RUNNING', ''
        started = self.fleet_started = self.now()
        finished_at = None              # when all tasks were done (the robots drive home then)
        self.event(f'fleet mission started: {", ".join(b.box_id for b in boxes)}')
        while True:
            if goal_handle is not None and goal_handle.is_cancel_requested:
                self.fleet_state, self.failure_reason = 'CANCELED', 'cancelled by operator'
                for r in self.robots.values():
                    if r.mission is not None:
                        await r.mission[1].cancel_goal_async()
                break
            now = self.now()
            self.update_availability(now)
            self.track_tasks()
            await self.manage_zones(now)
            await self.guard_humans(now)
            await self.detect_conflicts(now)
            await self.pull_over_idle(now)
            await self.free_turning_space(now)
            await self.resolve_conflicts(now)
            self.dispatch_idle(now)
            if self.registry.finished():
                finished_at = finished_at if finished_at is not None else now
            if self.registry.finished() and (
                    self.everyone_home() or now - finished_at > self.cfg['home_budget']):
                if not self.everyone_home():
                    away = ', '.join(r.id for r in self.robots.values() if not self.home(r))
                    self.event(f'the mission is finished, but not every robot is home after '
                               f'{self.cfg["home_budget"]:.0f} s: {away}', warn=True)
                self.fleet_state = ('MISSION_COMPLETE' if self.registry.all_delivered()
                                    else 'MISSION_FAILED')
                if self.fleet_state == 'MISSION_FAILED':
                    self.failure_reason = '; '.join(
                        f'{t.task_id}: {t.state} ({t.failure_reason})'
                        for t in self.registry.tasks.values() if t.state != DELIVERED)
                break
            if now - started > self.cfg['mission_timeout']:
                self.fleet_state, self.failure_reason = 'MISSION_FAILED', 'mission timeout'
                break
            if goal_handle is not None:
                done = len(self.registry.delivered_boxes())
                goal_handle.publish_feedback(RunMission.Feedback(
                    state=self.fleet_state, boxes_delivered_count=done,
                    boxes_total=len(self.registry.box_ids)))
            self.publish_status()
            await self.sleep(0.5)
        delivered = self.registry.delivered_boxes()
        failed = [b for b in self.registry.box_ids if b not in delivered]
        msg = (f'{self.fleet_state}: delivered {len(delivered)}/{len(self.registry.box_ids)} '
               f'({", ".join(delivered) or "none"}) in {self.now() - started:.0f} s; '
               f'{self.conflict_count} conflicts')
        handover = [t for t in self.registry.tasks.values() if t.legs_total > 1]
        if handover:
            msg += '; legs: ' + ', '.join(
                f'{t.task_id} {t.state.lower()} ({t.owner or "-"})' for t in handover)
        if self.failure_reason:
            msg += f'; {self.failure_reason}'
        self.event(msg, warn=self.fleet_state != 'MISSION_COMPLETE')
        self.publish_status()
        self.write_record(started)
        result = RunMission.Result(success=self.fleet_state == 'MISSION_COMPLETE',
                                   boxes_delivered=delivered, boxes_failed=failed, message=msg)
        if goal_handle is not None:
            if self.fleet_state == 'CANCELED':
                goal_handle.canceled()
            elif result.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        return result

    # ------------------------------------------------------------------ availability

    def update_availability(self, now):
        for r in self.robots.values():
            fresh = r.heartbeat is not None and now - r.heartbeat <= self.cfg['heartbeat_timeout']
            ready = r.status.localized and r.status.nav_ready and r.status.systems_ready
            ok = fresh and ready and r.status.state != 'FAULT' and now >= r.benched_until
            if ok and r.lost and r.mission is not None:
                # The robot is back after it was declared lost. Its
                # task can have a different robot now.
                self.event(f'{r.id} is back; cancelling its stale mission goal', warn=True)
                self.executor.create_task(self._cancel_mission(r))
                ok = False
            if r.available and not ok:
                why = ('heartbeat lost' if not fresh else
                       'not localized' if not r.status.localized else
                       'Nav2 not active' if not r.status.nav_ready else
                       'controllers not running' if not r.status.systems_ready else
                       'FAULT' if r.status.state == 'FAULT' else 'benched')
                self.event(f'{r.id} unavailable ({why})', warn=True)
                if not fresh:
                    r.lost = True
                    self._orphan_tasks(r, why)
            if ok and not r.available:
                self.event(f'{r.id} available')
                r.lost = False
            r.available = ok

    async def _cancel_mission(self, r):
        _task, handle = r.mission
        await handle.cancel_goal_async()

    def _orphan_tasks(self, r, why):
        for t in self.registry.owned_by(r.id) if self.registry else []:
            # From the start of the pickup, the forks can be in (or below) the pallet.
            if t.state in (PICKUP_IN_PROGRESS, PICKED_UP, DELIVERY_IN_PROGRESS):
                self.registry.hold(t.task_id, f'{r.id} {why} with the load state unknown')
                self.event(f'{t.task_id} HELD: {r.id} {why} during {t.state}; not reassigned '
                           'until the load is checked', warn=True)
            else:
                self.registry.release(t.task_id, r.id, f'{r.id} {why} before pickup')
                self.event(f'{t.task_id} released for reassignment ({r.id} {why})', warn=True)

    # ------------------------------------------------------------------ task tracking

    def track_tasks(self):
        for r in self.robots.values():
            s = r.status
            if s is None or self.registry is None:
                continue
            for t in self.registry.owned_by(r.id):
                try:
                    if t.box_id in s.boxes_delivered:
                        self.registry.advance(t.task_id, DELIVERED, r.id,
                                              'placement verified by the robot')
                        self.event(f'{t.box_id} DELIVERED by {r.id} '
                                   f'(QR destination {t.qr_destination_id or "?"})')
                    elif t.box_id in s.boxes_picked:
                        new = (DELIVERY_IN_PROGRESS if s.state in (
                            'NAVIGATING_TO_DESTINATION', 'PLACING') else PICKED_UP)
                        if t.state != new and not (t.state == DELIVERY_IN_PROGRESS):
                            self.registry.advance(t.task_id, new, r.id, s.mission_state)
                    elif s.state == 'PICKING' and s.current_box_id == t.box_id:
                        self.registry.advance(t.task_id, PICKUP_IN_PROGRESS, r.id,
                                              s.mission_state)
                except TransitionError as e:
                    self.get_logger().error(f'task tracking: {e}')
                if s.current_box_id == t.box_id and s.current_destination_id:
                    t.qr_destination_id = s.current_destination_id

    def _on_mission_result(self, r, task_id, future):
        r.mission = None
        res = future.result()
        result = res.result
        t = self.registry.tasks[task_id]
        if t.owner != r.id:
            return                              # already released or given to a different robot
        if t.box_id in result.boxes_delivered:
            if t.state != DELIVERED:
                self.registry.advance(task_id, DELIVERED, r.id, 'mission result')
                self.event(f'{t.box_id} DELIVERED by {r.id}')
            return
        r.failures += 1
        carrying = r.status is not None and r.status.carrying
        if t.state in (PICKED_UP, DELIVERY_IN_PROGRESS) or carrying:
            self.registry.hold(task_id, f'{r.id}: {result.message}')
            self.event(f'{task_id} HELD after {r.id} failed with the load on its forks: '
                       f'{result.message}', warn=True)
        elif t.state in ACTIVE:
            self.registry.release(task_id, r.id, result.message)
            # A robot that fails at once would use all the attempts of the task in seconds.
            r.benched_until = max(r.benched_until, self.now() + self.cfg['failure_cooldown'])
            self.event(f'{task_id} released after {r.id} failed before lifting: '
                       f'{result.message}', warn=True)

    # ------------------------------------------------------------------ allocation

    def drop_id(self, t):
        """
        Place where a task puts its load down.

        The robot reads the *final* destination from the QR label of the box and the
        coordinator follows that label (the configuration can be out of date). The first leg
        of a handover is the exception: its load goes to the transfer station, which the label
        never names.
        """
        if not t.final:
            return t.destination_id
        return t.qr_destination_id or t.destination_id

    def _place_xy(self, place_id):
        m = self.mission_cfg
        if place_id in m.pickups:
            s = m.staging_pose(m.pickups[place_id])
        else:
            s = m.destination_staging(place_id)
        return (s.x, s.y)

    def station_occupied(self, task):
        """
        Return True if the transfer station of a first leg still holds the load of another box.

        Two boxes that share one station must not be put there at the same time. The first leg
        of the next box waits until the second robot has lifted the load that waits there
        (PICKED_UP). With a station of its own for each box this never happens.
        """
        if task.final:
            return False
        for other in self.registry.tasks.values():
            if (other.box_id != task.box_id and other.pickup_id == task.destination_id
                    and other.predecessor
                    and other.state in (AVAILABLE, RESERVED, ASSIGNED, PICKUP_IN_PROGRESS)
                    and self.registry.tasks[other.predecessor].state == DELIVERED):
                return True
        return False

    def dispatch_idle(self, now):
        if self.registry is None:
            return
        avail = [r for r in self.robots.values() if r.available]
        # At the start, the robots become ready one after the other (a few seconds). A plan for
        # the first robot alone gives it tasks that the second robot would do better: wait until
        # every robot is ready (at most `start_grace` s).
        if len(avail) < len(self.robots) and now - self.fleet_started < self.cfg['start_grace']:
            return
        idle = [r for r in avail if self.is_idle(r)]
        self.dispatch_joint(idle)
        idle = [r for r in idle if not r.dispatching]
        joint = {b for jl in self.mission_cfg.joint_loads for b in jl.parts}
        unassigned = [t for t in self.registry.unassigned()
                      if t.box_id not in joint and not self.station_occupied(t)]
        if idle and unassigned:
            views = []
            for r in avail:
                v = RobotView(r.id, *r.pose, failures=r.failures, **self.caps[r.id])
                owned = self.registry.owned_by(r.id)
                if owned:
                    t = owned[0]
                    drop = self._place_xy(self.drop_id(t))
                    v.ready_x, v.ready_y = drop
                    v.remaining = straight_route(self.alloc_cfg)('', r.pose, drop)
                    if v.speed > 0:
                        v.remaining = v.remaining / v.speed
                    v.targets = [drop]
                views.append(v)
            tasks = [TaskView(t.task_id, self._place_xy(t.pickup_id),
                              self._place_xy(t.destination_id), t.reserved_for,
                              mass_kg=self.mission_cfg.box_mass(t.box_id),
                              lift_height=max(
                                  self.mission_cfg.destinations[t.destination_id].surface_height,
                                  self.mission_cfg.pickup_surface_height(t.pickup_id))
                              + self.lift_margin)
                     for t in unassigned]
            # A task that no robot of the fleet can do (mass or lift height): do not plan it.
            all_views = [RobotView(rid, 0.0, 0.0, **c) for rid, c in self.caps.items()]
            for tv in unassignable(all_views, tasks):
                self.registry.hold(tv.task_id, f'no robot can do it (mass {tv.mass_kg:.0f} kg, '
                                               f'fork height {tv.lift_height:.2f} m)')
                self.event(f'{tv.task_id} cannot be done by any robot of the fleet (mass '
                           f'{tv.mass_kg:.0f} kg, fork height {tv.lift_height:.2f} m)', warn=True)
                tasks.remove(tv)
            assignment, makespan, total = plan(views, tasks, cfg=self.alloc_cfg)
            for rid, seq in assignment.items():
                for tv in seq:
                    self.registry.reserve(tv.task_id, rid)
            text = '; '.join(f'{rid}: {", ".join(t.task_id for t in seq) or "-"}'
                             for rid, seq in assignment.items())
            if text != getattr(self, '_last_plan', ''):
                where = ', '.join(f'{v.robot_id} at ({v.x:.1f}, {v.y:.1f})' for v in views)
                unit = 's' if any(v.speed > 0 for v in views) else 'm'
                self.event(f'allocation: {text} (makespan {makespan:.1f} {unit}, total '
                           f'{total:.1f} {unit}; {where})')
                self._last_plan = text
            for r in idle:
                # the first task of the plan whose places no other robot uses now
                seq = [tv for tv in assignment.get(r.id, [])
                       if not self.zone_busy(tv.task_id, r.id)]
                if seq:
                    granted, t, reason = self.registry.claim(
                        self.registry.tasks[seq[0].task_id].box_id, r.id)
                    if granted:
                        r.dispatching = True
                        r.home_failures = 0
                        self.executor.create_task(self.dispatch(r, t))
        for r in idle:
            # The robot is idle and has no more tasks: park at home, out of the path of all robots.
            # If a home navigation fails, try again (home_attempts) until the robot is at home.
            if not r.dispatching and not r.mission and r.nav is None and not r.yields and \
                    not any(t.reserved_for == r.id for t in self.registry.unassigned()) and \
                    not self.home(r) and r.home_failures < self.cfg['home_attempts'] and \
                    not self.busy_robot_near(r) and not self.person_near_home(r):
                self.send_nav(r, 'home', r.home)

    def dispatch_joint(self, idle):
        """
        Give the parts of a joint load to as many idle robots at once (or to nobody).

        All the parts of one load must be lifted at the same time, so a load starts only when
        there are enough idle robots. The robots take the parts in the order that minimises the
        way to the pickups. Each robot must be able to carry its share of the mass and to lift to
        the height of the places. A load that the fleet cannot carry is held.
        """
        for jl in self.mission_cfg.joint_loads:
            try:
                tasks = [self.registry.by_box(b) for b in jl.parts]
            except KeyError:
                continue                          # this mission does not carry the whole load
            if not all(t.state in (AVAILABLE, RESERVED) for t in tasks):
                continue
            free = [r for r in idle if not r.dispatching and r.pose is not None]
            if len(free) < len(tasks):
                continue
            share = jl.mass / len(tasks)
            best = None
            for order in itertools.permutations(free, len(tasks)):
                if self.cfg['joint_leader'] and order[0].id != self.cfg['joint_leader']:
                    continue                      # the first part goes to the leader robot
                if any(share > self.caps[r.id]['max_load_kg'] or
                       self._lift_height(t) > self.caps[r.id]['max_lift']
                       for r, t in zip(order, tasks)):
                    continue
                way = sum(math.dist(r.pose[:2], self._place_xy(t.pickup_id))
                          for r, t in zip(order, tasks))
                if best is None or way < best[0]:
                    best = (way, order)
            if best is None:
                if len(free) == len(self.robots):
                    for t in tasks:
                        self.registry.hold(t.task_id, f'no robots can carry {share:.0f} kg each')
                    self.event(f'joint load {jl.load_id} cannot be carried by this fleet '
                               f'({share:.0f} kg each part)', warn=True)
                continue
            order = best[1]
            self.event(f'joint load {jl.load_id}: '
                       + ', '.join(f'{t.box_id} -> {r.id}' for r, t in zip(order, tasks)))
            for r, t in zip(order, tasks):
                granted, claimed, _ = self.registry.claim(t.box_id, r.id)
                if granted:
                    r.dispatching = True
                    r.home_failures = 0
                    self.executor.create_task(self.dispatch(r, claimed))

    def _lift_height(self, t):
        return max(self.mission_cfg.destinations[t.destination_id].surface_height,
                   self.mission_cfg.pickup_surface_height(t.pickup_id)) + self.lift_margin

    def joint_partners(self, a, b):
        """Return True if the robots `a` and `b` carry the parts of one joint load."""
        if self.registry is None:
            return False
        for t in self.registry.owned_by(a.id):
            load = self.mission_cfg.joint_of(t.box_id)
            if load is not None and any(o.box_id in load.parts
                                        for o in self.registry.owned_by(b.id)):
                return True
        return False

    # ------------------------------------------------------------------ pull over

    def busy_robot_near(self, r):
        """
        Return True if driving home would cross the work of a different robot.

        A robot without a task does not drive home while a different robot works near it and the
        way home passes the working robot or its zone (within `pullover_corridor` m): the drive
        would cross the way of the working robot. It waits at a free place (it goes there if it is
        in the way: `pull_over_idle`).
        """
        if r.pose is None:
            return False
        for o in self.robots.values():
            if (o.id == r.id or o.pose is None or not (
                    o.dispatching or o.mission is not None or self.registry.owned_by(o.id))
                    or math.dist(o.pose, r.pose) > self.cfg['home_wait_radius']):
                continue
            zone = self.zones.get(self.target_zone(o))
            for q, margin in [(o.pose, 0.0)] + ([(zone[:2], zone[2])] if zone else []):
                near = segment_distance(q, r.pose, r.home[:2])
                if near < self.cfg['pullover_corridor'] + margin:
                    return True
        return False

    def intended_points(self, o):
        """
        Return points of the way that robot `o` will drive: a line to its place (staging pose).

        A robot that waits (its mission is paused) or has just started has no Nav2 plan, but it
        will drive to its place. A pull-over place must not be on that way.
        """
        if self.registry is None or o.pose is None:
            return []
        owned = self.registry.owned_by(o.id)
        if not owned:
            return []
        t, m = owned[0], self.mission_cfg
        place = (self.drop_id(t) if t.state in (PICKED_UP, DELIVERY_IN_PROGRESS)
                 else t.pickup_id)
        pose = m.destinations[place].pose if place in m.destinations else m.pickups.get(place)
        if pose is None:
            return []
        s = m.staging_pose(pose)
        n = int(math.dist(o.pose, (s.x, s.y)) / 0.5) + 1
        return [(o.pose[0] + (s.x - o.pose[0]) * i / n, o.pose[1] + (s.y - o.pose[1]) * i / n)
                for i in range(n + 1)]

    def send_pullover(self, r, other, path):
        """Send robot `r` to a free place beside the way of robot `other`. Return the place."""
        if other.pose is None:
            return None
        zone = self.zones.get(self.target_zone(other))
        return self.pull_over_from(r, [other.pose] + list(path) + self.intended_points(other),
                                   [zone] if zone else (), other.id)

    def pull_over_from(self, r, avoid, zones, who, corridor=None, fallback=None,
                       cooldown=None, max_distance=None):
        """
        Send robot `r` to a free place away from the points `avoid`. Return the place.

        fallback: [(avoid, corridor)] for more tries if the first finds no place.
        """
        if self.pullover_map is None or r.pose is None:
            return None
        now = self.now()
        # A place never lies next to a person (whatever the reason of the pull over): the
        # people seen now and the places where they were in the last 10 s.
        persons = self.people(now) + self.tracker.trail(now, 10.0) if self.cfg['humans'] else []
        if r.nav is not None and r.nav[0] == 'pull over':
            # on its way, unless its place is next to a person (then a new place)
            if not any(math.dist(r.nav[1][:2], h) < self.cfg['human_corridor'] for h in persons):
                return None
        if now < r.pullover_next:               # it got a place a moment ago (no thrashing)
            return None
        r.pullover_next = now + (self.cfg['pullover_cooldown'] if cooldown is None
                                 else cooldown)
        if persons and not any(h in avoid for h in persons):
            avoid = list(avoid) + persons
            fallback = [(list(pts) + persons, clear) for pts, clear in fallback or []] + [
                (list(avoid), self.cfg['human_corridor'])]
        tries = [(avoid, corridor or self.cfg['pullover_corridor'])] + list(fallback or [])
        spot = None
        for points, clear in tries:
            spot = find_pullover(self.pullover_map, r.pose, points, zones,
                                 self.cfg['pullover_clearance'], clear,
                                 max_distance or self.cfg['pullover_max_distance'],
                                 heading=(r.status.yaw if r.status is not None
                                          and self.cfg['pullover_turn_cost'] > 0 else None),
                                 turn_cost=self.cfg['pullover_turn_cost'])
            if spot is not None:
                break
        if spot is None:
            self.event(f'{r.id} is in the way of {who}: no place to pull over', warn=True)
            return None
        self.send_nav(r, 'pull over', spot)
        self.event(f'{r.id} pulls over to ({spot[0]:.1f}, {spot[1]:.1f}) for {who}')
        return spot

    def people(self, now, remembered=False):
        """
        Return the positions of the people that are seen now (not at a place with pallets).

        With `remembered` also the people who stood still when the robots lost sight of them.
        """
        found = self.tracker.positions(now, remembered)
        m = self.mission_cfg
        if not found or m is None:
            return found
        places = [(p.x, p.y) for p in m.pickups.values()] + \
                 [(d.pose.x, d.pose.y) for d in m.destinations.values()]
        return [h for h in found
                if all(math.dist(h, q) > self.cfg['human_place_exclusion'] for q in places)]

    def person_near_home(self, r):
        """
        Return True if a person stands (or stood a moment ago) near the home of robot `r`.

        The robot does not park next to a person: the swing of its forks is 1.45 m, and its
        front LiDAR does not see a person at its side. The places where a person was seen in
        the last 20 s count too (a person who rests there is not always in view).
        """
        now = self.now()
        points = self.people(now) + self.tracker.trail(now, 20.0)
        return any(math.dist(h, r.home[:2]) < self.cfg['human_home_clear'] for h in points)

    def zones_of_others(self, r):
        """Return the zones where the other robots work: a spot must not be inside."""
        zones = []
        for o in self.robots.values():
            zone = self.zones.get(self.target_zone(o)) if o is not r else None
            if zone and o.pose is not None and math.dist(o.pose, zone[:2]) < zone[2] + 1.5:
                zones.append(zone)
        return zones

    def avoid_robots(self, r):
        """Return the poses and the ways of the other robots near `r` (a spot must be far)."""
        points = []
        for o in self.robots.values():
            if o is r or o.pose is None or r.pose is None or math.dist(o.pose, r.pose) > 12.0:
                continue
            points.append(o.pose)
            if o.status is not None:
                points += [(q.x, q.y) for q in o.status.path_ahead]
            points += self.intended_points(o)
        return points

    async def guard_humans(self, now):
        """
        Stop the robots near a person: a person is always the priority.

        A robot whose position or path is near a person, or whose body is on the way that a
        walking person goes in the next seconds, stops. It continues `human_clear_time` s after
        the person is away. A robot that can move goes to a free place away from the person.
        This is a layer above the safety of each robot (the collision monitor and the LiDAR stay
        the last protection).
        """
        if not self.cfg['humans']:
            return
        seen = self.people(now)
        known = self.people(now, remembered=True)
        for r in self.robots.values():
            if r.pose is None or r.status is None:
                continue
            # A robot without a mission (it goes home or pulls over) also keeps away from a
            # person who stood still and went out of its view (it reverses and turns); a robot
            # on a mission waits only for the people that it sees (the memory made it slow).
            path = [(p.x, p.y) for p in r.status.path_ahead]
            if r.status.mission_running:
                # ... but a person who stands within `human_close_memory` m of the robot or its
                # path stays known: close to the robot the person is out of the view of the
                # sensors (the run reg4/1 drove into a person who stood still next to the load).
                close = self.cfg['human_close_memory']
                people = seen + [h for h in known if h not in seen and min(
                    [math.dist(h, r.pose)] + [math.dist(h, (p.x, p.y))
                                              for p in r.status.path_ahead]) < close]
            else:
                people = known
            tracks = [(p, v) for p, v in self.tracker.tracks(now, True) if p in people]
            cid = f'HUMAN:{r.id}'
            radius = self.cfg['human_radius']
            velocity = dict(tracks)
            cy, sy = math.cos(r.status.yaw), math.sin(r.status.yaw)
            body = [(r.pose[0] + d * cy, r.pose[1] + d * sy)
                    for d in (-0.8, -0.4, 0.0, 0.4, 0.8, 1.2, 1.6, 2.0)]
            ahead_path = [q for q in path if math.dist(q, r.pose) < 4.0]
            near = []
            for h in people:
                if min([math.dist(h, r.pose)] + [math.dist(h, q) for q in path]) >= radius:
                    continue
                v = velocity.get(h, (0.0, 0.0))
                if not self.cfg['human_soft'] or math.hypot(*v) < 0.25:
                    near.append(h)            # a person who stands: the robot waits (as before)
                    continue
                # A walking person who is near: the robot stops only if the person is very
                # close, or goes towards its body or its next metres of path. A person who walks
                # past or away does not stop it (it lost 10 s for each crossing).
                pts = predicted_way(h, v, self.cfg['human_horizon'])
                clear = self.cfg['human_way_clear']
                on_course = pts and min(math.dist(q, b) for q in pts
                                        for b in body + ahead_path) < clear
                if on_course or min(math.dist(h, b) for b in body) < self.cfg['human_hard']:
                    near.append(h)
            # A person who walks towards the robot: its body (the forks too) is on the way of the
            # person in the next seconds -> it stops and goes away from that way.
            way = []
            for pos, vel in tracks:
                pts = predicted_way(pos, vel, self.cfg['human_horizon'])
                if pts and math.dist(pos, r.pose) < 8.0 and min(
                        math.dist(b, q) for b in body for q in pts) < self.cfg['human_way_clear']:
                    way += pts
                    near = near or [pos]
            if near:
                r.human_seen = now
                if cid not in r.yields:
                    where = f'({near[0][0]:.1f}, {near[0][1]:.1f})'
                    r.human_since = now
                    self.event(f'{r.id} stops for a person at {where}', warn=True)
                    self.report_conflict('HUMAN', ['human', r.id], where, 'human', r.id,
                                         'a person has the priority', 'ACTIVE', False)
                    await self.yield_robot(r, cid)
                # the robots that carry one load stop and go together (the load is rigid)
                joint = [o for o in self.robots.values()
                         if o is not r and self.joint_partners(r, o)]
                for o in joint:
                    o.human_seen = now
                    if f'HUMAN:{o.id}' not in o.yields:
                        await self.yield_robot(o, f'HUMAN:{o.id}')
                manipulating = r.status.state in ('PICKING', 'PLACING')
                # The person who stands in front of the robot waits for it, and the robot waits
                # for the person: it must go away at once (a new route to a free place), not
                # wait. A robot that picks or places cannot move: the person waits.
                reach = min(math.dist(h, b) for h in near for b in body)
                # A person inside the swing of the forks (1.45 m + the person): the robot must not
                # turn on the spot (the forks swing towards the person: two runs in four came
                # within 0.2 m of a person that stood still, while the forklift turned 80 degrees
                # in the same place). It cancels a pull over (a turn), backs up straight (the rear
                # LiDAR guards it) and goes to a free place after that, when the person is farther.
                swing = min(math.dist(h, r.pose) for h in near) < self.cfg['human_swing']
                # A robot with a load does not back up for a person: with 2.7 m of length it
                # backed into the pocket between a rack and a column of the hall and stood there
                # for 270 s (rear blocked, forks at the column). It stays stopped; the person
                # goes away or steps back.
                backup = self.cfg['human_backup'] > 0 and not r.status.carrying and not joint
                # A person who walks past is gone in a few seconds: waiting costs less than a
                # pull over or a backup (the robot drives away from its goal, turns, and
                # comes back when the person is long gone). Only a person who stays near it
                # for `human_patience` s makes it move.
                patient = now - r.human_since >= self.cfg['human_patience']
                if swing and not manipulating and backup:
                    if r.nav is not None and r.nav[0] == 'pull over':
                        await self.end_pullover(r)
                    if (patient and r.status.rear_state in ('CLEAR', 'WARN')
                            and r.human_backups < 1 and self.now() >= r.pullover_next):
                        r.human_backups += 1
                        dist, speed = self.cfg['human_backup'], self.cfg['human_backup_speed']
                        if self.send_backup(r, dist, speed):
                            r.pullover_next = self.now() + dist / speed + 1.0
                            self.event(f'{r.id} backs up {dist:.1f} m for a person (no turn on '
                                       'the spot)')
                # A robot with a load does not pull over for a person who only walks across its
                # way (a stop is enough, the person is gone in seconds): the turn with a load of
                # 2 m of length left two robots facing a column in the middle of the hall, and
                # Nav2 did not get them out for 140 to 200 s. A person who stands near it
                # (within `human_reach`) still makes it go to a free place.
                elif not manipulating and not joint and not (
                        swing and self.cfg['human_backup'] > 0) and (
                        patient and ((way and not r.status.carrying)
                                     or reach < self.cfg['human_reach'])):
                    # Away from the way and from the places where people walked (a patrol
                    # returns), and, if there is such a place, from the other robots and their
                    # ways (the spot next to a robot in the same narrow aisle jammed two robots).
                    person = way + near + self.tracker.trail(now, self.cfg['human_trail'])
                    others = self.avoid_robots(r)
                    clear = self.cfg['human_corridor']
                    self.pull_over_from(r, person + others, self.zones_of_others(r), 'a person',
                                        self.cfg['pullover_corridor'],
                                        [(person + others, clear), (person, clear)],
                                        self.cfg['human_cooldown'],
                                        self.cfg['human_pullover_max'])
            elif cid in r.yields and now - r.human_seen >= self.cfg['human_clear_time']:
                await self.end_pullover(r)
                await self.resume_robot(r, cid)
                r.human_backups = 0
                self.event(f'{r.id} continues: the person is away')
                self.report_conflict('HUMAN', ['human', r.id], '', 'human', r.id,
                                     'the person went away', 'RESOLVED', True)

    def make_way(self, c):
        """Send the yielding robot of a path conflict beside the way if it stands in it."""
        pr, yl = self.robots[c.priority], self.robots[c.yielder]
        if pr.status is None or yl.status is None:
            return
        path = [(p.x, p.y) for p in pr.status.path_ahead]
        if path_conflict(pr.pose, path, yl.pose, [], self.cfg['path_clearance'],
                         self.cfg['path_lookahead'])[0]:
            if self.send_pullover(yl, pr, path):
                c.recovery = f'{yl.id} pulls over beside the way'

    def clear_destination(self, c, pr, yl, path):
        """
        Send the yielding robot out of the destination zone of the priority robot.

        A robot that gives way and stands in or at the edge of the zone of the target of the
        other robot (for example, its home) is not on the path, so `make_way` does not move it.
        The other robot drives around it, reaches the zone, finds the zone occupied and waits
        there for the yielding robot, which waits for it. That cyclic wait lasted 34 s in a
        Gazebo run (the 90 s budget of the home runs was then too short). Here the yielding
        robot goes at once to a place outside the zone and beside the way. `send_pullover` has
        the cooldown, and it keeps a pull over that is on its way.
        """
        zone = self.zones.get(self.target_zone(pr))
        # The body is long (the tail or the forks reach 1.4 m from the centre): a robot that
        # stands at the edge of the zone already covers the target pose of the other robot.
        if zone is None or yl.pose is None or not in_zone(
                yl.pose, (zone[0], zone[1], zone[2] + self.cfg['body_reach'])):
            return
        if self.send_pullover(yl, pr, path):
            c.recovery = f'{yl.id} leaves {pr.id} destination zone'
            self.event(f'{c.id}: {c.recovery}')
            self.publish_conflict(c)

    async def end_pullover(self, r):
        """Stop a pull over (the robot continues its work from where it is)."""
        if r.nav is not None and r.nav[0] == 'pull over':
            handle = r.nav[2]
            r.nav = None
            if handle is not None:
                await handle.cancel_goal_async()

    async def pull_over_idle(self, now):
        """Send a robot without a task beside the way if it blocks a working robot."""
        if self.pullover_map is None:
            return
        # A robot without a task that stands in a zone, and a robot waits for the zone: it goes
        # beside the way at once, and the waiting robot does not meet it later.
        for c in list(self.conflicts.values()):
            r, b = self.robots.get(c.priority), self.robots.get(c.yielder)
            if (c.kind == 'ZONE' and getattr(c, 'gate', False) and c.mode == 'wait'
                    and r is not None and b is not None and r.status is not None
                    and b.status is not None and r.nav is None and not r.status.nav_active
                    and self.is_idle(r)):
                self.send_pullover(r, b, [(p.x, p.y) for p in b.status.path_ahead])
        # A robot without a task that stands in the way of a robot that works: it goes beside the
        # way before the working robot has to stop or look for a way around it. No timer, and the
        # working robot does not need to be stuck: only where it will drive and where the idle
        # robot stands.
        for o in self.robots.values():
            if o.pose is None or o.status is None or self.is_idle(o):
                continue
            path = [(p.x, p.y) for p in o.status.path_ahead] or self.intended_points(o)
            if not path:
                continue
            for r in self.robots.values():
                if (r is o or r.pose is None or r.nav is not None or r.status is None
                        or r.status.nav_active or not self.is_idle(r)):
                    continue
                if path_conflict(o.pose, path, r.pose, [], self.cfg['pullover_corridor'],
                                 self.cfg['path_lookahead'])[0]:
                    self.send_pullover(r, o, path)

    async def free_turning_space(self, now):
        """
        Give a robot that cannot turn the room to turn: a short straight move.

        A robot with forks (and a load) sweeps a circle of about 1.6 m when it turns on the
        spot. Next to a column or a rack of the map there is less room: Nav2 does not allow the
        rotation and the robot stands for minutes (four runs with a person: 100 to 270 s, always
        1.5 m from the column in the hall). The cause is known (not enough free space at the
        pose of a robot that navigates), so there is no timer on the position: the time counts
        only while it tries to navigate and does not move, the pauses for a person do not reset
        it (each one cancels the Nav2 goal and with it the progress check of Nav2). The robot
        goes straight, forward or back, to the nearest place with room to turn, and continues.
        """
        if self.pullover_map is None:
            return
        for r in self.robots.values():
            s, cid = r.status, f'ESCAPE:{r.id}'
            if s is None or r.pose is None:
                continue
            if cid in r.yields:
                if now >= r.escape_until:
                    await self.resume_robot(r, cid)
                    r.stall.reset()
                continue
            pose = (s.x, s.y, s.yaw)
            navigating = s.state in ('NAVIGATING_TO_PICKUP', 'NAVIGATING_TO_DESTINATION')
            stalled = r.stall.update(now, pose, navigating and not r.yields,
                                     bool(r.yields) and s.state in ('PAUSED',) + MOVING_STATES)
            if stalled < self.cfg['escape_after'] or r.yields or not navigating:
                continue
            r.stall.reset()
            move = escape_move(self.pullover_map, pose, self.cfg['turn_clear'],
                               self.cfg['escape_max'])
            if move is None or any(math.dist(h, r.pose) < self.cfg['human_swing']
                                   for h in self.people(now)):
                continue
            if move < 0 and s.rear_state not in ('CLEAR', 'WARN'):
                continue
            speed = self.cfg['escape_speed']
            await self.yield_robot(r, cid)
            sent = (self.send_backup(r, -move, speed) if move < 0
                    else self.send_forward(r, move, speed))
            if not sent:
                await self.resume_robot(r, cid)
                continue
            r.escape_until = now + abs(move) / speed + 2.0
            self.event(f'{r.id} has no room to turn at ({s.x:.1f}, {s.y:.1f}): goes '
                       f'{"back" if move < 0 else "forward"} {abs(move):.1f} m', warn=True)

    def send_forward(self, r, distance, speed):
        if not r.drive.server_is_ready():
            self.event(f'{r.id}: drive_on_heading action unavailable', warn=True)
            return False
        goal = DriveOnHeading.Goal()
        goal.target.x = abs(distance)
        goal.speed = speed
        goal.time_allowance.sec = 30
        r.drive.send_goal_async(goal)
        return True

    def zone_busy(self, task_id, robot_id):
        """
        Return True if a task of a different robot needs a zone that this task needs too.

        The task waits (it stays planned) until that robot has finished at the place. Places at
        one position are one zone (the decks of a rack): two robots must not drive to the same
        staging pose in turns of a few seconds. Tasks with places of their own never wait.
        """
        t = self.registry.tasks[task_id]
        mine = task_zones(self.zone_alias.get(t.pickup_id, t.pickup_id),
                          self.zone_alias.get(t.destination_id, t.destination_id), False)
        for o in self.robots.values():
            if o.id == robot_id:
                continue
            for ot in self.registry.owned_by(o.id):
                theirs = task_zones(
                    self.zone_alias.get(ot.pickup_id, ot.pickup_id),
                    self.zone_alias.get(self.drop_id(ot), self.drop_id(ot)),
                    ot.state in (PICKED_UP, DELIVERY_IN_PROGRESS))
                shared = mine & theirs
                if shared:
                    key = (task_id, robot_id, ot.task_id)
                    if key not in self._waits_logged:
                        self._waits_logged.add(key)
                        self.event(f'{task_id} waits for {robot_id}: {o.id} works at '
                                   f'{", ".join(sorted(shared))} for {ot.task_id}')
                    return True
        return False

    def is_idle(self, r):
        s = r.status
        return (r.available and not r.dispatching and r.mission is None and not r.yields
                and s is not None and not s.mission_running and
                not self.registry.owned_by(r.id))

    async def dispatch(self, r, t, claimed=False):
        """Offer the task to the robot. An accepted goal is the acknowledgement."""
        r.dispatching = True
        try:
            # for example, the robot goes home: stop that first
            if r.nav is not None:
                handle = r.nav[2]
                # The handle is None while the goal waits for its acceptance (send_nav). A
                # cleared r.nav makes the late acceptance cancel the goal (a crash here stopped
                # the coordinator in the racks mission).
                r.nav = None
                if handle is not None:
                    await handle.cancel_goal_async()
            for attempt in range(self.cfg['ack_retries'] + 1):
                if not r.run.wait_for_server(timeout_sec=0.0):
                    await self.sleep(min(2.0, self.cfg['ack_timeout']))
                    if not r.run.server_is_ready():
                        continue
                goal = RunMission.Goal(box_ids=[t.box_id], skip_return_home=True,
                                       leg=t.leg if t.legs_total > 1 else 0)
                send = r.run.send_goal_async(goal)
                handle = await self.wait(send, self.cfg['ack_timeout'])
                if handle is None:
                    # A late acknowledgement must not start a second
                    # owner: cancel it when it arrives.
                    send.add_done_callback(lambda f: f.result() and f.result().accepted and
                                           f.result().cancel_goal_async())
                    self.event(f'{t.task_id} offer to {r.id}: no acknowledgement '
                               f'(attempt {attempt + 1})', warn=True)
                    continue
                if not handle.accepted:
                    self.event(f'{t.task_id} rejected by {r.id} (attempt {attempt + 1})',
                               warn=True)
                    await self.sleep(1.0)
                    continue
                r.mission = (t.task_id, handle)
                handle.get_result_async().add_done_callback(
                    lambda f, r=r, tid=t.task_id: self._on_mission_result(r, tid, f))
                self.event(f'{t.task_id} ({t.box_id}) assigned to {r.id}, acknowledged '
                           f'[{t.assignment_id}]')
                return
            self.registry.release(t.task_id, r.id, 'assignment not acknowledged')
            r.benched_until = self.now() + self.cfg['comm_cooldown']
            r.failures += 1
            self.event(f'{r.id} did not acknowledge {t.task_id}: task released, robot benched '
                       f'for {self.cfg["comm_cooldown"]:.0f} s', warn=True)
        finally:
            r.dispatching = False

    # ------------------------------------------------------------------ navigation helpers

    def send_nav(self, r, purpose, target):
        goal = NavigateToPose.Goal(pose=PoseStamped())
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = target[0], target[1]
        goal.pose.pose.orientation.z = math.sin(target[2] / 2)
        goal.pose.pose.orientation.w = math.cos(target[2] / 2)
        r.nav = (purpose, target, None)

        def accepted(f):
            h = f.result()
            if h is None or not h.accepted:
                r.nav = None
                return
            if r.nav is None or r.nav[1] != target:
                h.cancel_goal_async()
                return
            r.nav = (purpose, target, h)
            h.get_result_async().add_done_callback(
                lambda f: self._nav_done(r, purpose, target, f))
        if not r.nav_client.server_is_ready():
            r.nav = None
            return
        r.nav_client.send_goal_async(goal).add_done_callback(accepted)
        self.event(f'{r.id}: navigating to {purpose} ({target[0]:.1f}, {target[1]:.1f})')

    def _nav_done(self, r, purpose, target, future):
        if r.nav is None or r.nav[1] != target:
            return                      # replaced (for example, cancelled for a yield)
        r.nav = None
        status = future.result().status if future.result() is not None else None
        if purpose != 'home':
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            r.home_failures = 0
        elif status != GoalStatus.STATUS_CANCELED:
            r.home_failures += 1
            pose = f'({r.pose[0]:.2f}, {r.pose[1]:.2f})' if r.pose else 'unknown'
            self.event(f'{r.id}: home navigation ended with status {status} at {pose} '
                       f'(attempt {r.home_failures}/{self.cfg["home_attempts"]})', warn=True)

    def home(self, r):
        """At home from the estimate of the robot (Nav2 is successful in 8 cm / 3.4 deg)."""
        return r.at(r.home, self.cfg['home_tolerance'])

    def everyone_home(self):
        # If a robot has no more home attempts, it does not block the completion. The
        # warnings above stay in the record.
        live = [r for r in self.robots.values() if r.available]
        return all((self.home(r) or r.home_failures >= self.cfg['home_attempts']
                    or self.person_near_home(r)) and
                   (r.nav is None or self.person_near_home(r)) and r.mission is None
                   and not r.dispatching for r in live)

    # ------------------------------------------------------------------ yielding

    async def call(self, client, timeout=5.0):
        if not client.wait_for_service(timeout_sec=0.0):
            return None
        return await self.wait(client.call_async(Trigger.Request()), timeout)

    async def yield_robot(self, r, cid):
        first = not r.yields
        r.yields.add(cid)
        if not first:
            return
        if r.status is not None and r.status.mission_running:
            res = await self.call(r.pause_cli)
            r.paused = bool(res and res.success)
            self.event(f'{r.id} yields ({cid}): mission pause -> '
                       f'{res.message if res else "no response"}')
        elif r.nav is not None and r.nav[0] != 'pull over':
            purpose, target, h = r.nav
            r.nav, r.nav_resend = None, (purpose, target)
            if h is not None:
                await h.cancel_goal_async()
            self.event(f'{r.id} yields ({cid}): {purpose} navigation cancelled')

    async def resume_robot(self, r, cid):
        r.yields.discard(cid)
        if r.yields:
            return
        if r.paused:
            res = await self.call(r.resume_cli)
            r.paused = not (res and res.success)
            self.event(f'{r.id} resumes: {res.message if res else "no response"}')
        if r.nav_resend is not None:
            purpose, target = r.nav_resend
            r.nav_resend = None
            self.send_nav(r, purpose, target)

    # ------------------------------------------------------------------ zones

    def target_zone(self, r):
        s = r.status
        if s is None:
            return ''
        owned = self.registry.owned_by(r.id) if self.registry else []
        if owned:
            t = owned[0]
            if s.state in ('NAVIGATING_TO_DESTINATION', 'PLACING') or t.state in (
                    PICKED_UP, DELIVERY_IN_PROGRESS):
                return self.zone_alias.get(self.drop_id(t), self.drop_id(t))
            return self.zone_alias.get(t.pickup_id, t.pickup_id)
        if (r.nav is not None and r.nav[0] == 'home') or r.nav_resend:
            return f'HOME_{r.id}'
        return ''

    async def manage_zones(self, now):
        """
        Reserve the zone of the place where each robot works, and settle every meeting once.

        A robot that wants a zone (its target) meets the robots that hold it or stand in it.
        For each of them the arbiter gives ONE decision (conflicts.PairArbiter). The robot that has
        the priority goes on (it takes a reservation of a weaker robot). A weaker robot that stands
        in the zone, or whose path leads into the zone of a robot that works there, waits where
        it is (outside, if it has not entered). A stronger robot makes the robot wait, never the
        reverse: the order is strict, thus a cyclic wait cannot happen, and the memory of
        the arbiter keeps the decision, thus the robots are not paused and resumed in turns.
        """
        self.reservations.expire(now)
        self.arbiter.expire(now)
        wanted = {}                    # conflict id -> (priority robot, waiting robot, zone, rule)
        for r in self.robots.values():
            if r.status is None:
                continue
            target = self.target_zone(r) if r.available else ''
            for z in self.reservations.held_by(r.id, now):
                inside = in_zone(r.pose, self.zones[z]) if z in self.zones else False
                if z == target or inside:
                    self.reservations.grant(z, r.id, now)            # renew
                else:
                    self.reservations.release(z, r.id)
            if not target or target not in self.zones:
                continue
            zone = self.zones[target]
            holder = self.reservations.holder(target, now)
            blockers = [holder] if holder and holder != r.id and holder in self.robots else []
            blockers += [o.id for o in self.robots.values() if o.id != r.id and
                         o.pose is not None and in_zone(o.pose, zone) and o.id not in blockers]
            # the robots that carry one load work side by side: no zone priority between them
            blockers = [b for b in blockers if not self.joint_partners(r, self.robots[b])]
            stronger, weaker = [], []
            for bid in blockers:
                b = self.robots[bid]
                if b.status is None:
                    continue
                pr, _, rule = self.arbiter.decide(self.contender(r, b), self.contender(b, r), now)
                (stronger if pr == bid else weaker).append((bid, rule))
            cid = f'ZONE:{target}:{r.id}'
            blocked = bool(stronger)
            if blocked:
                self.reservations.release(target, r.id)
            else:
                if holder and holder != r.id:                      # a weaker robot had reserved it
                    self.reservations.release(target, holder)
                self.reservations.grant(target, r.id, now, 'enter')
                for bid, rule in weaker:
                    b = self.robots[bid]
                    if in_zone(b.pose, zone) and self.target_zone(b) != target:
                        wanted[f'ZONE:{target}:{bid}'] = (r.id, bid, target, rule, False)
            near = math.dist(r.pose, zone[:2]) <= zone[2] + self.cfg['zone_approach_margin']
            if blocked and near and cid not in self.conflicts:
                other, rule = stronger[0]
                c = Conflict(cid, 'ZONE', other, r.id, target, now,
                             f'{target} reserved by / occupied by {other}: {rule}',
                             DeadlockMonitor())
                self.conflicts[cid] = c
                self.conflict_count += 1
                self.publish_conflict(c)
                await self.yield_robot(r, cid)
                c.applied = True
            elif blocked and cid in self.conflicts:
                await self.unblock_zone(self.conflicts[cid], stronger[0][0])
            elif not blocked and cid in self.conflicts:
                c = self.conflicts.pop(cid)
                c.status = 'RESOLVED'
                c.recovery = (c.recovery + '; ' if c.recovery else '') + \
                    f'{target} granted to {r.id}'
                await self.resume_robot(r, cid)
                self.publish_conflict(c, success=True)
        self.gate_paths(wanted, now)
        await self.apply_zone_waits(wanted, now)

    def gate_paths(self, wanted, now):
        """Find the robots whose path leads into the zone of a robot that works there."""
        # A robot that was told to wait or to go around keeps the decision while the robot with the
        # priority is in the zone, also when its task is done (it must leave first), and also if a
        # new plan avoids the zone (otherwise the keep-out area would flip on and off).
        for cid, c in self.conflicts.items():
            r = self.robots.get(c.priority)
            if (c.kind == 'ZONE' and getattr(c, 'gate', False) and c.resource in self.zones
                    and r is not None and r.pose is not None
                    and in_zone(r.pose, self.zones[c.resource])):
                wanted.setdefault(cid, (r.id, c.yielder, c.resource, c.rule, False))
        for r in self.robots.values():
            target = self.target_zone(r) if r.available and r.status is not None else ''
            if not target or target not in self.zones or r.pose is None:
                continue
            zone = self.zones[target]
            committed = (in_zone(r.pose, zone) and
                         self.reservations.holder(target, now) == r.id)
            if not committed:
                continue
            for b in self.robots.values():
                if (b.id == r.id or b.status is None or b.pose is None or not b.available
                        or in_zone(b.pose, zone) or self.target_zone(b) == target
                        or not b.status.nav_active or self.joint_partners(r, b)):
                    continue
                if not any(in_zone((p.x, p.y), zone) for p in b.status.path_ahead):
                    continue
                pr, _, rule = self.arbiter.decide(self.contender(r, b), self.contender(b, r), now)
                if pr == r.id:
                    wanted.setdefault(f'ZONE:{target}:{b.id}',
                                      (r.id, b.id, target, f'{rule}; its path crosses the zone',
                                       True))

    async def apply_zone_waits(self, wanted, now):
        """
        Start, judge and end the decisions that manage_zones and gate_paths made.

        A robot that must give way tries a route around the zone first (the zone is a keep-out
        area in its costmaps, `publish_keepouts`): it keeps moving, and Nav2 plans again. If the
        new plan still enters the zone after `reroute_timeout` s, or Nav2 has no plan, the robot
        waits (it is paused, as before). A robot that already stands in the zone waits at once.
        """
        for cid, (pr, yl, zid, rule, can_reroute) in wanted.items():
            if cid in self.conflicts:
                continue
            b = self.robots[yl]
            c = Conflict(cid, 'ZONE', pr, yl, zid, now,
                         f'{yl} must wait outside {zid}: {rule}', DeadlockMonitor())
            c.gate = True
            c.reroute_started = now
            c.mode = 'reroute' if (
                self.reroute and can_reroute and b.status is not None and b.status.nav_active
                and zid in self.zones
                and self.zone_distance(b, zid) > self.cfg['reroute_stop_distance']) else 'wait'
            self.conflicts[cid] = c
            self.conflict_count += 1
            if c.mode == 'reroute':
                c.resolution = f'{yl} goes around {zid}: {rule}'
                self.publish_conflict(c)
                self.event(f'{cid}: {yl} plans a route around {zid}')
                self.publish_keepouts()
            else:
                self.publish_conflict(c)
                await self.yield_robot(b, cid)
                c.applied = True
        for cid, c in list(self.conflicts.items()):
            if not (c.kind == 'ZONE' and getattr(c, 'gate', False)):
                continue
            if cid in wanted:
                if c.mode == 'reroute':
                    await self.judge_reroute(c, now)
                continue
            was_wait = c.mode == 'wait'
            if c.status != 'RESOLVED':
                c.status = 'RESOLVED'
                c.recovery = f'{c.priority} left {c.resource} or the path is free'
                self.publish_conflict(c, success=True)
            self.conflicts.pop(cid)
            if was_wait:
                await self.resume_robot(self.robots[c.yielder], cid)
            else:
                self.publish_keepouts()

    async def judge_reroute(self, c, now):
        """Decide if the new plan of the robot avoids the zone, or if the robot must wait."""
        b = self.robots[c.yielder]
        path = [(p.x, p.y) for p in b.status.path_ahead] if b.status is not None else []
        verdict = reroute_verdict(now, c.reroute_started, self.cfg['reroute_timeout'], path,
                                  self.zones[c.resource], bool(b.status and b.status.nav_active),
                                  self.cfg['keepout_margin'], self.zone_distance(b, c.resource),
                                  self.cfg['reroute_stop_distance'])
        if verdict == 'rerouted':
            c.mode, c.status = 'rerouted', 'RESOLVED'
            c.recovery = f'{c.yielder} plans a route around {c.resource}'
            self.event(f'{c.id}: {c.recovery}')
            self.publish_conflict(c, success=True)
        elif verdict == 'give_up':
            c.mode = 'wait'
            c.recovery = f'no route around {c.resource}: {c.yielder} waits'
            c.resolution = f'{c.yielder} waits; {c.priority} has right of way ({c.rule})'
            self.event(f'{c.id}: {c.recovery}', warn=True)
            self.publish_conflict(c)
            self.publish_keepouts()
            await self.yield_robot(b, c.id)
            c.applied = True

    def zone_distance(self, r, zone_id):
        """Distance (m) from the robot to the edge of a zone (0 inside it)."""
        zone = self.zones[zone_id]
        return max(0.0, math.dist(r.pose, zone[:2]) - zone[2]) if r.pose is not None else 0.0

    def publish_keepouts(self):
        """Give each robot the zones that it must go around now (the points of the discs)."""
        zones = {rid: set() for rid in self.keepout_pubs}
        for c in self.conflicts.values():
            if (c.kind == 'ZONE' and getattr(c, 'gate', False)
                    and getattr(c, 'mode', '') in ('reroute', 'rerouted')):
                zones[c.yielder].add(c.resource)
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        for rid, pub in self.keepout_pubs.items():
            cloud = [(x, y, 0.1) for z in sorted(zones[rid])
                     for x, y in disc_points(self.zones[z], self.cfg['keepout_spacing'])]
            pub.publish(point_cloud2.create_cloud_xyz32(header, cloud))

    async def unblock_zone(self, c, other_id):
        """Make sure that the robot in the path really goes out of the zone."""
        o = self.robots.get(other_id)
        if o is None or o.status is None or c.moved_away:
            return
        # Cyclic wait: the robot in the zone yields to the robot that waits for this zone.
        for cid in list(o.yields):
            oc = self.conflicts.get(cid)
            if oc is not None and oc.priority == c.yielder:
                c.moved_away = True
                c.recovery = f'cyclic wait broken: {o.id} may leave the zone first'
                self.event(f'{c.id}: {c.recovery}', warn=True)
                oc.status, oc.recovery = 'RESOLVED', f'released to clear {c.resource}'
                self.conflicts.pop(cid, None)
                await self.resume_robot(o, cid)
                self.publish_conflict(oc, success=True)
                return
        # The robot is parked in the zone of a different robot and has no task: send it home.
        idle = (not o.status.mission_running and o.nav is None and not o.yields and
                o.mission is None and not o.dispatching)
        if idle and not self.home(o):
            c.moved_away = True
            c.recovery = f'{o.id} idle in {c.resource}: sent home'
            self.event(f'{c.id}: {c.recovery}')
            self.send_nav(o, 'home', o.home)

    # ------------------------------------------------------------------ path / rear conflicts

    def carrying(self, r):
        """
        Load on the forks from the task lifecycle (picked up, not delivered yet).

        Do not use the load_detected value of the lift (from the effort). During a head-on
        meeting in Gazebo, it was true for a short time on an empty robot. The right of way
        must not depend on a temporary value.
        """
        owned = self.registry.owned_by(r.id) if self.registry else []
        return any(t.state in (PICKED_UP, DELIVERY_IN_PROGRESS) for t in owned)

    def contender(self, r, other):
        zone = self.target_zone(r)
        inside = (zone in self.zones and self.reservations.holder(zone, self.now()) == r.id
                  and in_zone(r.pose, self.zones[zone]))
        theirs = self.target_zone(other)
        blocking = theirs in self.zones and in_zone(r.pose, self.zones[theirs])
        return Contender(r.id, carrying=self.carrying(r), inside_own_zone=inside,
                         moving=r.status.speed > 0.05 and not r.yields,
                         in_others_target=blocking,
                         manipulating=r.status.state in ('PICKING', 'PLACING'),
                         holds_target=(theirs in self.zones and
                                       self.reservations.holder(theirs, self.now()) == r.id))

    async def detect_conflicts(self, now):
        live = [r for r in self.robots.values() if r.available and r.status is not None]
        for i, a in enumerate(live):
            for b in live[i + 1:]:
                if any(set(c.id.split(':')[1:]) >= {a.id, b.id}
                       for c in self.conflicts.values()
                       if c.kind in ('PATH', 'HEAD_ON', 'DEADLOCK')):
                    continue
                if math.dist(a.pose, b.pose) > self.cfg['conflict_check_distance']:
                    continue
                if self.joint_partners(a, b):
                    continue                      # one load: they go side by side on purpose
                sa, sb = a.status, b.status
                if not (sa.nav_active and sb.nav_active):
                    continue                      # Nav2 itself goes around a stationary robot
                pa = [(p.x, p.y) for p in sa.path_ahead]
                pb = [(p.x, p.y) for p in sb.path_ahead]
                c1 = path_conflict(a.pose, pa, b.pose, pb, self.cfg['path_clearance'],
                                   self.cfg['path_lookahead'])
                c2 = path_conflict(b.pose, pb, a.pose, pa, self.cfg['path_clearance'],
                                   self.cfg['path_lookahead'])
                if not (c1[0] or c2[0]):
                    continue
                head_on = abs(math.cos(sa.yaw - sb.yaw) + 1.0) < 0.3
                pr, yl, rule = self.arbiter.decide(self.contender(a, b), self.contender(b, a),
                                                   now)
                cid = f'PATH:{pr}:{yl}'
                kind = 'HEAD_ON' if head_on else 'PATH'
                point = c1[2] or c2[2]
                c = Conflict(cid, kind, pr, yl,
                             f'({point[0]:.1f}, {point[1]:.1f})' if point else '',
                             now, rule, DeadlockMonitor(self.cfg['deadlock_timeout'],
                                                        self.cfg['deadlock_window'],
                                                        self.cfg['deadlock_min_progress']))
                c.monitor.start(now)
                c.yielder_path = pb if yl == b.id else pa
                self.conflicts[cid] = c
                self.conflict_count += 1
                self.publish_conflict(c)
                await self.yield_robot(self.robots[yl], cid)
                c.applied = True
                self.make_way(c)
        # A different robot blocks the rear.
        for r in live:
            s = r.status
            if s.rear_state != 'STOP' or not (s.mission_running or s.nav_active):
                continue
            c, si = math.cos(s.yaw), math.sin(s.yaw)
            for o in live:
                if o.id == r.id or self.joint_partners(r, o):
                    continue                      # one load: they move together on purpose
                dx, dy = o.pose[0] - s.x, o.pose[1] - s.y
                along, side = c * dx + si * dy, -si * dx + c * dy
                cid = f'REAR:{r.id}:{o.id}'
                if along < -0.5 and along > -(1.25 + self.cfg['rear_conflict_range'] + 1.2) \
                        and abs(side) < 1.8 and cid not in self.conflicts:
                    # The pair has ONE decision. If an earlier conflict gave the priority to the
                    # other robot (a path or a zone conflict a moment ago), the reversing robot
                    # waits for it: it does not move anyway (rear STOP), and no robot is paused
                    # for it. Without an earlier decision the reversing robot has the priority.
                    earlier = self.arbiter.peek(r.id, o.id, now)
                    if earlier is not None and earlier[0] == o.id:
                        continue
                    self.arbiter.override(r.id, o.id, 'reversing: its rear is blocked', now)
                    cf = Conflict(cid, 'REAR_BLOCKED', r.id, o.id, f'behind {r.id}', now,
                                  f'{r.id} is reversing and its rear LiDAR sees {o.id}',
                                  DeadlockMonitor())
                    self.conflicts[cid] = cf
                    self.conflict_count += 1
                    self.publish_conflict(cf)
                    await self.yield_robot(o, cid)
                    cf.applied = True
                    # The robot behind it is in its way: it goes beside the way at once (a free
                    # place from the map). Only if there is none, it goes home after a wait.
                    if self.send_pullover(o, r, self.rear_points(r)):
                        cf.moved_away = True
                        cf.recovery = f'{o.id} pulls over beside the way'
                        self.publish_conflict(cf)

    def rear_points(self, r):
        """Return points of the way behind a reversing robot (where it drives next)."""
        s = r.status
        reach = 1.25 + self.cfg['rear_conflict_range'] + 1.2
        return [(s.x - math.cos(s.yaw) * d, s.y - math.sin(s.yaw) * d)
                for d in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, reach)]

    async def resolve_conflicts(self, now):
        for cid, c in list(self.conflicts.items()):
            if c.kind == 'ZONE':
                if now - c.start > self.cfg['escalate_after'] and c.status == 'ACTIVE':
                    c.status = 'ESCALATED'
                    self.publish_conflict(c)
                continue
            pr, yl = self.robots[c.priority], self.robots[c.yielder]
            if pr.status is None or yl.status is None or not c.applied:
                continue
            if c.kind == 'REAR_BLOCKED':
                done = pr.status.rear_state != 'STOP' or not pr.available
                if done:
                    c.status, c.recovery = 'RESOLVED', c.recovery or 'rear path clear'
                    self.conflicts.pop(cid)
                    await self.end_pullover(yl)
                    await self.resume_robot(yl, cid)
                    self.publish_conflict(c, success=True)
                elif now - c.start > self.cfg['rear_wait_before_move'] and not c.moved_away:
                    c.moved_away = True
                    c.recovery = f'{yl.id} sent to its waiting location (home)'
                    self.event(f'{cid}: {c.recovery}')
                    yl.nav_resend = None
                    self.send_nav(yl, 'waiting location', yl.home)
                    self.publish_conflict(c)
                continue
            pa = [(p.x, p.y) for p in pr.status.path_ahead]
            # The yielding robot blocks the priority robot if it stands on the path in front of it
            # (checked at each cycle). Only then a priority robot that does not move is a deadlock.
            in_way = path_conflict(pr.pose, pa, yl.pose, [], self.cfg['path_clearance'],
                                   self.cfg['path_lookahead'])[0]
            # A priority robot that stands because of its own work (it picks or places) or
            # because it does not navigate is not stuck: it does not want to move.
            wants_to_move = (pr.status.nav_active and
                             pr.status.state not in ('PICKING', 'PLACING'))
            c.monitor.update(now, pr.pose, in_way and wants_to_move)
            # The conflict is found when the robots are still far apart (conflict_check_distance),
            # so the first make_way of detect_conflicts often does not see the yielding robot on
            # the path yet (path_lookahead). It stands where it was stopped, in the way, until the
            # priority robot arrives. So test again in each cycle: the cooldown of the pull over
            # stops repeated orders.
            if in_way:
                self.make_way(c)
            self.clear_destination(c, pr, yl, pa)
            # The same test as the detection: the path in front of the priority robot against the
            # position of the yielding robot and the route on which it stopped.
            still = path_conflict(pr.pose, pa, yl.pose, c.yielder_path,
                                  self.cfg['path_clearance'], self.cfg['path_lookahead'])[0]
            apart = math.dist(pr.pose, yl.pose) > self.cfg['resume_distance']
            arrived = not pr.status.nav_active and pr.nav is None and not pr.yields and \
                not pr.status.mission_running
            if not pr.available or arrived or (pa and not still and apart):
                c.status = 'RESOLVED'
                c.recovery = c.recovery or 'priority robot passed'
                self.conflicts.pop(cid)
                await self.end_pullover(yl)
                await self.resume_robot(yl, cid)
                self.publish_conflict(c, success=True)
                continue
            if c.monitor.deadlocked(now):
                if not c.backed_up and yl.status.rear_state in ('CLEAR', 'WARN'):
                    c.backed_up = True
                    c.recovery = (f'deadlock: {yl.id} backs up '
                                  f'{self.cfg["backoff_distance"]:.1f} m (rear clear)')
                    self.event(f'{cid}: {c.recovery}', warn=True)
                    self.send_backup(yl)
                elif not c.flipped:
                    c.flipped = True
                    c.recovery = (f'deadlock: right of way swapped to {yl.id} '
                                  f'({yl.id} rear {yl.status.rear_state})')
                    self.event(f'{cid}: {c.recovery}', warn=True)
                    c.priority, c.yielder = yl.id, pr.id
                    self.arbiter.override(yl.id, pr.id, 'deadlock swap', now)
                    c.yielder_path = pa
                    c.resolution = f'{pr.id} waits; {yl.id} has right of way (deadlock swap)'
                    await self.yield_robot(pr, cid)
                    await self.end_pullover(yl)
                    await self.resume_robot(yl, cid)
                elif c.status == 'ACTIVE':
                    c.status = 'ESCALATED'
                    c.recovery += '; unresolved: operator attention'
                    self.event(f'{cid}: ESCALATED', warn=True)
                    self.separate(c, pr, yl, pa)
                else:
                    # still stuck after the escalation (two forklifts head to head near a
                    # home for 270 s in one run, a person had moved them there): the robot
                    # that gives way goes to a free place away from the other robot, again and
                    # again, until the way is free
                    self.separate(c, pr, yl, pa)
                c.monitor.start(now)
                c.kind = 'DEADLOCK'
                self.publish_conflict(c)
            elif now - c.start > self.cfg['escalate_after'] and c.status == 'ACTIVE':
                c.status = 'ESCALATED'
                self.publish_conflict(c)

    def separate(self, c, pr, yl, path):
        """Send the robot that gives way to a free place away from the priority robot."""
        spot = self.send_pullover(yl, pr, path)
        if spot:
            c.recovery = f'{yl.id} goes to a free place beside the way (deadlock)'
            self.event(f'{c.id}: {c.recovery}', warn=True)

    def send_backup(self, r, distance=None, speed=0.1):
        if not r.backup.server_is_ready():
            self.event(f'{r.id}: backup action unavailable', warn=True)
            return False
        goal = BackUp.Goal()
        goal.target.x = -abs(distance or self.cfg['backoff_distance'])
        goal.speed = speed
        goal.time_allowance.sec = 30
        r.backup.send_goal_async(goal)
        return True

    # ------------------------------------------------------------------ reporting

    def report_conflict(self, kind, robots, resource, priority, yielder, resolution, status,
                        ok):
        self.conflict_count += 1
        c = Conflict(f'{kind}:{":".join(robots)}', kind, priority, yielder, resource,
                     self.now(), resolution, None)
        c.status, c.resolution = status, resolution
        self.publish_conflict(c, success=ok)

    def publish_conflict(self, c, success=False):
        e = ConflictEvent()
        e.header.stamp = self.get_clock().now().to_msg()
        e.conflict_id, e.type = c.id, c.kind
        e.robots = [c.priority, c.yielder]
        e.tasks = [(self.registry.owned_by(rid)[0].task_id
                    if self.registry and self.registry.owned_by(rid) else '')
                   for rid in e.robots]
        e.resource, e.priority_robot, e.yielding_robot = c.resource, c.priority, c.yielder
        e.resolution = c.resolution + (f'; {c.recovery}' if c.recovery else '')
        e.status = c.status
        e.wait_time = float(self.now() - c.start)
        e.recovery_succeeded = success
        self.conflict_pub.publish(e)
        self.events.append((round(self.now(), 1), f'conflict {e.type} {e.status}: '
                            f'{e.resolution} [{e.resource}] waited {e.wait_time:.1f} s'))
        self.get_logger().info(f'conflict {e.conflict_id} {e.type} {e.status}: '
                               f'{e.resolution} (waited {e.wait_time:.1f} s)')

    def publish_status(self):
        msg = FleetStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.fleet_state
        now = self.now()
        if self.registry is not None:
            for tid in self.registry.order:
                t = self.registry.tasks[tid]
                msg.tasks.append(TaskState(
                    task_id=t.task_id, box_id=t.box_id, pickup_id=t.pickup_id,
                    destination_id=t.destination_id, qr_destination_id=t.qr_destination_id,
                    state=t.state, owner=t.owner, reserved_for=t.reserved_for,
                    assignment_id=t.assignment_id, attempts=t.attempts,
                    last_update=t.last_update, last_confirmed=t.last_confirmed,
                    failure_reason=t.failure_reason, leg=t.leg, legs_total=t.legs_total))
        msg.robots = [r.status for r in self.robots.values() if r.status is not None]
        msg.available_robots = [r.id for r in self.robots.values() if r.available]
        msg.reservations = [Reservation(resource_id=x.resource, owner=x.owner, stamp=x.stamp,
                                        expires=x.expires, direction=x.direction)
                            for x in self.reservations.items.values() if x.expires > now]
        msg.conflicts_detected = self.conflict_count
        msg.conflicts_resolved = sum(1 for _, e in self.events if 'RESOLVED' in e)
        msg.failure_reason = self.failure_reason
        self.status_pub.publish(msg)

    def write_record(self, started):
        data = {'final_state': self.fleet_state, 'started': started, 'ended': self.now(),
                'failure_reason': self.failure_reason,
                'tasks': {t.task_id: {'box': t.box_id, 'state': t.state, 'owner': t.owner,
                                      'qr_destination': t.qr_destination_id,
                                      'leg': t.leg, 'legs_total': t.legs_total,
                                      'attempts': t.attempts,
                                      'last_confirmed': t.last_confirmed}
                          for t in self.registry.tasks.values()},
                'task_log': [{'t': round(a, 1), 'task': b, 'from': c, 'to': d, 'robot': e,
                              'reason': f} for a, b, c, d, e, f in self.registry.log],
                'events': [{'t': t, 'event': e} for t, e in self.events],
                'conflicts_detected': self.conflict_count}
        try:
            os.makedirs(self.record_dir, exist_ok=True)
            path = os.path.join(self.record_dir, datetime.datetime.now().strftime(
                'fleet_%Y%m%d_%H%M%S.json'))
            with open(path, 'w') as f:
                json.dump(data, f, indent=2)
            self.get_logger().info(f'fleet record written to {path}')
        except OSError as e:
            self.get_logger().warn(f'could not write the fleet record: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = Coordinator()
    try:
        # Some messages cause an rclpy error. This occurred in the two-robot graph:
        # 'Unable to convert call argument'. Discard the message and continue.
        while rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except RuntimeError as exc:
                if not rclpy.ok():
                    break                   # the node stops
                node.get_logger().error(f'dropped a message that could not be taken: {exc}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
