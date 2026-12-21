"""
Load-handling skills: PickupLoad and PlaceLoad action servers.

The two skills start at a staging pose (Nav2 moves the robot there). They use only data
from the robot:
  - QR detections (/perception/qr_detections)
  - TF (odom, map)
  - the LiDAR (/scan)
  - the lift (SetForkHeight action, load estimate on /fork/state)
  - the drive (/cmd_vel/approach through twist_mux).
The simulator never moves the load. The forks go into the pallet pockets and lift the
pallet by contact.

Concurrency: the action callbacks are coroutines. They wait for futures (actions,
services, a 20 Hz tick). Thus, a single-threaded executor keeps all subscriptions active.
"""

import collections
import math
import os
import signal

from forklift_control.load_handling_logic import (approach_command, ApproachGains,
                                                  choose_detection, docking_pose,
                                                  face_depth_correction, fork_heights,
                                                  holonomic_command, is_aligned, line_errors,
                                                  load_pose_from_qr, load_supported,
                                                  nominal_load_in_base, pickup_heights,
                                                  placement_poses, plausible_load_in_base,
                                                  Pose2D, RobustTarget, staging_behind,
                                                  strafe_command, turn_command)
from forklift_interfaces.action import PickupLoad, PlaceLoad, SetForkHeight
from forklift_interfaces.msg import ForkState, QrDetectionArray, SafetyStatus
from forklift_task_manager.joint_carry import slow_factor
from forklift_task_manager.joint_sync import JointSync
from forklift_task_manager.mission_config import default_mission_path, load_mission
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener


class HandlingFailure(Exception):

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class LoadHandler(Node):

    def __init__(self):
        super().__init__('load_handler')
        self.seen = collections.Counter()      # detection statistics of the last identify
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.mission = load_mission(p('mission_file', '') or default_mission_path())
        self.fork_min_height = p('fork_min_height', 0.05)
        self.fork_thickness = p('fork_thickness', 0.04)
        self.heel_x = p('heel_x', 0.38)
        self.lidar_x = p('lidar_x', 0.25)
        self.insert_fork_top = p('insert_fork_top', 0.07)
        self.transport_clearance = p('transport_clearance', 0.18)
        self.place_clearance = p('place_clearance', 0.05)
        self.release_gap = p('release_gap', 0.05)
        self.retract_straight = p('retract_straight', 1.0)
        # Above this deck height the camera checks the load before the forks go down (the
        # camera is on the carriage: lowering first would take the QR code out of its view).
        self.verify_raised_above = p('verify_raised_above', 0.35)
        self.heel_gap = p('heel_gap', 0.02)
        self.pre_insert_tip_gap = p('pre_insert_tip_gap', 0.10)
        self.lateral_tol = p('lateral_tolerance', 0.03)
        self.heading_tol = math.radians(p('heading_tolerance_deg', 2.0))
        self.location_tol = p('location_tolerance', 0.30)
        self.location_yaw_tol = math.radians(p('location_yaw_tolerance_deg', 15.0))
        self.placement_tol = p('placement_tolerance', 0.15)
        self.placement_yaw_tol = math.radians(p('placement_yaw_tolerance_deg', 8.0))
        self.face_tol = p('platform_face_tolerance', 0.12)
        self.face_depth_max = p('face_depth_correction_max', 0.10)
        self.face_depth_min = p('face_depth_correction_min', 0.01)
        self.platform_reach = p('platform_reach', 0.30)
        self.platform_face_margin = p('platform_face_margin', 0.04)
        decel = p('dock_decel', 0.4)
        strafe = p('approach_strafe_speed', 0.30)
        self.approach_gains = ApproachGains(max_speed=p('approach_speed', 0.12), decel=decel,
                                            max_strafe=strafe)
        # The fork tips reach the pallet after pre_insert_tip_gap. The entry zone adds the length
        # of the pocket entrance.
        self.insert_gains = ApproachGains(
            max_speed=p('insert_speed', 0.06), decel=decel, entry_speed=p('entry_speed', 0.15),
            max_strafe=p('insert_strafe_speed', 0.04),
            lateral_gain=p('insert_lateral_gain', 0.0),
            entry_length=self.pre_insert_tip_gap + p('entry_zone_length', 0.20))
        self.reverse_gains = ApproachGains(max_speed=p('reverse_speed', 0.06), decel=decel,
                                           max_strafe=strafe)
        self.turn_max_angular = p('turn_speed', 0.4)
        # Robots that can move sideways (Mecanum) remove the lateral error with a sideways speed.
        self.holonomic = p('holonomic', False)
        self.strafe_speed = p('strafe_speed', 0.10)
        self.stationary_time = p('stationary_time', 0.5)
        self.align_settle = p('align_settle_time', 0.3)
        self.align_samples = p('align_samples', 6)
        self.align_retries = p('alignment_retries', 2)
        self.retry_backoff = p('retry_backoff', 0.4)
        self.detect_timeout = p('detection_timeout', 8.0)
        self.min_detections = p('min_detections', 5)
        self.verify_partner_wait = p('verify_partner_wait', 10.0)   # s: wait for the partner
        self.stationary_timeout = p('stationary_timeout', 5.0)
        self.stall_time = p('stall_time', 2.0)
        self.lift_timeout = p('lift_timeout', 30.0)
        self.settle_time = p('load_settle_time', 1.0)
        self.measure_time = p('load_measure_time', 1.0)
        self.load_low, self.load_high = p('load_low_fraction', 0.5), p('load_high_fraction', 2.0)
        self.release_max_kg = p('release_max_kg', 5.0)
        self.verify_timeout = p('verify_timeout', 8.0)
        self.staging_tol = p('staging_tolerance', 0.25)
        self.staging_yaw_tol = math.radians(p('staging_yaw_tolerance_deg', 10.0))
        self.max_segment = p('max_docking_segment', 3.0)
        self.nav_timeout = p('navigation_timeout', 300.0)

        # for example, "forklift_1/" in a multi-robot configuration
        prefix = p('frame_prefix', '')
        self.base_frame, self.odom_frame = prefix + 'base_footprint', prefix + 'odom'
        self.rear_block_timeout = p('rear_block_timeout', 90.0)
        self.rear = None
        self.load_in_base = None       # the measured position of the load on the forks
        self.injected = set()          # steps where the test hook has fired
        self.odom = None
        self.fork = None
        self.scan = None
        self.detections = None
        self._tick = Future()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(Odometry, 'odometry/filtered',
                                 lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(ForkState, 'fork/state', lambda m: setattr(self, 'fork', m), 10)
        self.create_subscription(SafetyStatus, 'safety/rear_status',
                                 lambda m: setattr(self, 'rear', (self.now(), m)), 10)
        self.create_subscription(LaserScan, 'scan', lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.create_subscription(String, 'handling/prepare', self._on_prepare, 10)
        self.create_subscription(QrDetectionArray, 'perception/qr_detections',
                                 self._on_detections, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel/approach', 10)
        self.lift = ActionClient(self, SetForkHeight, 'fork/set_height')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.load_state = self.create_client(SetBool, 'navigation/set_load_state')
        self.create_timer(0.05, self._on_tick)
        self.busy = False
        # the points where the forklifts of a joint load wait for each other
        self.sync = JointSync(self, self.mission)
        self.sync_timeout = p('joint_sync_timeout', 240.0)
        self.joint_lead_soft = p('joint_lead_soft', 0.03)     # m: the robot ahead may lead by this
        self.joint_lead_hard = p('joint_lead_hard', 0.12)     # m: and stops at this lead
        for name, action, cb in (('handling/pickup', PickupLoad, self._pickup),
                                 ('handling/place', PlaceLoad, self._place)):
            ActionServer(self, action, name, execute_callback=cb,
                         goal_callback=self._on_goal,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info('load_handler ready: /handling/pickup, /handling/place')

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

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_goal(self, _goal):
        if self.busy:
            self.get_logger().warn('rejecting goal: a handling action is already running')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_detections(self, msg):
        self.detections = msg

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        self.cmd_pub.publish(msg)

    def drive(self, v, w, vy=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        msg.twist.linear.y = float(vy)
        self.cmd_pub.publish(msg)

    def pose_in(self, frame):
        try:
            t = self.tf.lookup_transform(frame, self.base_frame, Time())
        except TransformException:
            return None
        return Pose2D(t.transform.translation.x, t.transform.translation.y,
                      yaw_of(t.transform.rotation))

    def frame_transform(self, target, source):
        """Planar transform target <- source as a Pose2D (latest)."""
        t = self.tf.lookup_transform(target, source, Time())
        return Pose2D(t.transform.translation.x, t.transform.translation.y,
                      yaw_of(t.transform.rotation))

    def check_cancel(self, goal_handle):
        if goal_handle.is_cancel_requested:
            raise HandlingFailure('CANCELED', 'cancelled by the client')

    async def joint_gate(self, goal_handle, box_id, point):
        """Wait for the other forklift(s) of a joint load at `point` (nothing for a normal box)."""
        why = await self.sync.gate(box_id, point, self.sync_timeout,
                                   lambda: goal_handle.is_cancel_requested)
        if why == 'cancelled':
            raise HandlingFailure('CANCELED', 'cancelled by the client')
        if why:
            raise HandlingFailure('PARTNER_FAILED', why)

    def inject_failure(self, box_id, step='PICKUP'):
        """
        Test hook: FORKLIFT_TEST_FAIL_FIRST_<step>=<box> makes the first try of that step fail.

        `step` is PICKUP, PLACE or VERIFY (the camera check of a placement). It is used to test
        the joint retry (both forklifts try again). It is off by default.
        """
        wanted = os.environ.get(f'FORKLIFT_TEST_FAIL_FIRST_{step}')
        if wanted == box_id and step not in self.injected:
            self.injected.add(step)
            raise HandlingFailure('ALIGNMENT_FAILED', 'injected failure (test hook)')

    # ------------------------------------------------------------------ building blocks

    async def require_stationary(self, goal_handle):
        deadline, still_since = self.now() + self.stationary_timeout, None
        while self.now() < deadline:
            self.check_cancel(goal_handle)
            if self.odom is not None:
                t = self.odom.twist.twist
                if abs(t.linear.x) < 0.02 and abs(t.linear.y) < 0.02 and abs(t.angular.z) < 0.02:
                    still_since = still_since or self.now()
                    if self.now() - still_since >= self.stationary_time:
                        return
                else:
                    still_since = None
            self.stop()
            await self.tick()
        raise HandlingFailure('NOT_STATIONARY', 'robot did not come to rest')

    async def reply(self, make_future, timeout, attempts, code, what):
        """
        Wait for a response (action goal, service). Send the request again if it is lost.

        A DDS response can be lost under load. An await without a time limit would then stop
        the skill for ever (seen: a pickup that did nothing for 18 minutes).
        """
        for _ in range(attempts):
            future = make_future()
            deadline = self.now() + timeout
            while not future.done() and self.now() < deadline:
                await self.tick()
            if future.done():
                return future.result()
            self.get_logger().warn(f'{what}: no response in {timeout:.0f} s, sending it again')
        raise HandlingFailure(code, f'{what}: no response after {attempts} requests')

    async def start_fork(self, height):
        """Send a lift goal and return at once. finish_fork() waits for the result."""
        if not self.lift.wait_for_server(timeout_sec=5.0):
            raise HandlingFailure('LIFT_FAILED', 'lift action server unavailable')
        handle = await self.reply(
            lambda: self.lift.send_goal_async(SetForkHeight.Goal(height=float(height))),
            6.0, 3, 'LIFT_FAILED', f'lift goal {height:.3f} m')
        if not handle.accepted:
            raise HandlingFailure('LIFT_FAILED', f'lift rejected height {height:.3f} m')
        return handle, handle.get_result_async(), self.now() + self.lift_timeout, height

    async def finish_fork(self, move, goal_handle):
        handle, result_future, deadline, height = move
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                await handle.cancel_goal_async()
                raise HandlingFailure('CANCELED', 'cancelled during lift motion')
            if self.now() > deadline:
                await handle.cancel_goal_async()
                raise HandlingFailure('LIFT_FAILED', 'lift did not finish in time')
            await self.tick()
        result = result_future.result().result
        if not result.success:
            raise HandlingFailure('LIFT_FAILED',
                                  f'lift to {height:.3f} m failed: {result.message}')

    def fork_is_at(self, height, tolerance=0.003):
        """Return True if the forks stand at `height` (for example, after the pre-positioning)."""
        f = self.fork
        return (f is not None and not f.moving and not f.fault and
                abs(f.height - height) <= tolerance)

    async def set_fork(self, height, goal_handle):
        if self.fork_is_at(height):
            return                  # a new goal takes about a second even if nothing moves
        await self.finish_fork(await self.start_fork(height), goal_handle)

    def _on_prepare(self, msg):
        """
        Move the forks while the mission manager navigates (the robot does not wait for the lift).

        'pickup' or 'pickup:<place>': forks to the insertion height (if empty; at the deck height
        of a pickup place on a rack). 'place:<destination>': forks to the raised placement height
        (if a load is on them). Nobody waits for the result. The skill
        sends the same height later: its goal replaces this one and returns when it is reached.
        """
        if self.busy or self.fork is None or not self.lift.server_is_ready():
            return
        kind, _, dest_id = msg.data.partition(':')
        if kind == 'pickup' and not self.fork.load_detected:
            height = self.pickup_heights(self.mission.pickup_surface_height(dest_id)).insert
        elif kind == 'place' and self.fork.load_detected and dest_id in self.mission.destinations:
            if any(b.destination == dest_id and self.mission.joint_of(b.box_id) is not None
                   for b in self.mission.boxes):
                return          # a joint load: both forks must rise together (after the gate)
            height = self.heights(self.mission.destinations[dest_id].surface_height).place_raised
        else:
            return
        self.lift.send_goal_async(SetForkHeight.Goal(height=float(height)))

    async def ensure_at_staging(self, goal_handle, staging):
        """
        Move to the staging pose (map frame) with Nav2 if the robot is not there.

        The docking controller is a short-range line follower. It has no path planning and no
        obstacle avoidance. Do not use it to move between locations.
        """
        try:
            robot = self.frame_transform('map', self.base_frame)
        except TransformException:
            raise HandlingFailure('LOCALIZATION_UNAVAILABLE', 'no map -> base_footprint')
        dist = math.hypot(robot.x - staging.x, robot.y - staging.y)
        yaw_err = abs(math.atan2(math.sin(robot.yaw - staging.yaw),
                                 math.cos(robot.yaw - staging.yaw)))
        if dist <= self.staging_tol and yaw_err <= self.staging_yaw_tol:
            return
        # After a failed attempt the robot stands at the pre-insertion pose, in front of the
        # staging pose and close to the platform: Nav2 cannot reverse there (a turn swings the
        # forks into the platform: 16 x 'Controller patience exceeded', the mission failed with
        # the load on the forks). It reverses straight to the staging pose, as after a release.
        try:
            odom_map = self.frame_transform(self.odom_frame, 'map')
            if staging_behind(robot, staging):
                self.get_logger().info(f'{dist:.2f} m from the staging pose, which is behind '
                                       'the robot: reversing straight to it')
                self.publish_feedback(goal_handle, 'reverse_to_staging')
                target = odom_map.compose(Pose2D(staging.x, staging.y, staging.yaw))
                await self.drive_to(goal_handle, 'reverse_to_staging', lambda: target,
                                    self.reverse_gains, reverse=True, stall_check=True,
                                    straight_for=self.retract_straight)
                await self.require_stationary(goal_handle)
                return
        except TransformException:
            pass
        except HandlingFailure as f:
            if f.code == 'CANCELED':
                raise
            self.get_logger().warn(f'reversing to the staging pose failed ({f.code}): Nav2')
        self.get_logger().info(f'{dist:.2f} m from the staging pose: navigating there first')
        self.publish_feedback(goal_handle, 'navigate_to_staging')
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise HandlingFailure('NAVIGATION_FAILED', 'Nav2 navigate_to_pose unavailable')
        goal = NavigateToPose.Goal(pose=PoseStamped())
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = staging.x, staging.y
        goal.pose.pose.orientation.z = math.sin(staging.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(staging.yaw / 2)
        handle = await self.reply(lambda: self.nav.send_goal_async(goal), 8.0, 3,
                                  'NAVIGATION_FAILED', 'Nav2 goal')
        if not handle.accepted:
            raise HandlingFailure('NAVIGATION_FAILED', 'Nav2 rejected the staging goal')
        result_future = handle.get_result_async()
        deadline = self.now() + self.nav_timeout
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                await handle.cancel_goal_async()
                raise HandlingFailure('CANCELED', 'cancelled while navigating to staging')
            if self.now() > deadline:
                await handle.cancel_goal_async()
                raise HandlingFailure('NAVIGATION_FAILED', 'navigation to staging timed out')
            await self.tick()
        if result_future.result().status != 4:          # GoalStatus.STATUS_SUCCEEDED
            raise HandlingFailure('NAVIGATION_FAILED', 'Nav2 did not reach the staging pose')
        await self.require_stationary(goal_handle)

    async def set_loaded(self, loaded):
        if not self.load_state.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('footprint manager unavailable; footprint not switched')
            return
        try:
            await self.reply(lambda: self.load_state.call_async(SetBool.Request(data=loaded)),
                             4.0, 3, 'LIFT_FAILED', 'footprint switch')
        except HandlingFailure:
            self.get_logger().warn('footprint not switched (no response)')

    async def measure_load(self, seconds):
        """Mean estimated load (kg) from /fork/state for `seconds` while the robot is stopped."""
        values, end = [], self.now() + seconds
        while self.now() < end:
            if self.fork is not None and not self.fork.moving:
                values.append(self.fork.estimated_load_kg)
            self.stop()
            await self.tick()
        return float(np.mean(values)) if values else float('nan')

    def detection_to_load(self, det, frame):
        """Load pose in `frame` from a QR detection (through TF at the image time)."""
        try:
            t = self.tf.lookup_transform(frame, det.header.frame_id,
                                         Time.from_msg(det.header.stamp),
                                         timeout=Duration(seconds=0.0))
        except TransformException:
            # The camera is on the fork carriage: its transform depends on the lift joint state.
            # Under a heavy load that state can be older than the image. If the forks do not
            # move, the latest transform is the transform at the image time.
            if self.fork is None or self.fork.moving:
                return None
            try:
                t = self.tf.lookup_transform(frame, det.header.frame_id, Time())
            except TransformException:
                return None
            self.seen['latest_transform'] += 1
        r_frame_cam = quat_to_matrix(t.transform.rotation)
        tr = t.transform.translation
        p = det.pose.position
        q = r_frame_cam @ np.array([p.x, p.y, p.z]) + [tr.x, tr.y, tr.z]
        normal = r_frame_cam @ quat_to_matrix(det.pose.orientation)[:, 2]
        return load_pose_from_qr(q[0], q[1], math.atan2(normal[1], normal[0]),
                                 self.mission.load.qr_center[0])

    def front_detection(self, msg, expected_box_id=None):
        """
        Return the detection of the load in front of the robot.

        The expected box wins; otherwise the load with the smallest |lateral| in the base frame.
        """
        candidates = []
        for det in msg.detections:
            if not det.pose_valid:
                self.seen['no_pose'] += 1
                continue
            load = self.detection_to_load(det, self.base_frame)
            if load is None:
                self.seen['no_transform'] += 1
                continue
            if load.x <= 0:
                self.seen['behind'] += 1
                continue
            candidates.append((det, load.y))
        chosen = choose_detection(candidates, expected_box_id)
        return chosen[0] if chosen else None

    async def identify(self, box, goal_handle):
        """Collect detections of the box in front. Return its robust load pose in odom."""
        target, deadline, last_seen = RobustTarget(), self.now() + self.detect_timeout, None
        unreadable = other = half = None
        load = self.mission.joint_of(box.box_id)
        partners = [b for b in load.parts if b != box.box_id] if load is not None else []
        self.seen = collections.Counter()
        while self.now() < deadline:
            self.check_cancel(goal_handle)
            msg, self.detections = self.detections, None
            if msg is not None:
                self.seen['messages'] += 1
                self.seen['detections'] += len(msg.detections)
                if any(not d.valid and d.payload == '' for d in msg.detections):
                    unreadable = True
                det = self.front_detection(msg, box.box_id)
                if det is not None:
                    self.seen[f'chosen:{det.box_id or "invalid"}'] += 1
                    if not det.valid:
                        other = f'invalid code {det.payload!r} ({det.rejection_reason})'
                    elif det.box_id in partners:
                        # the QR code of the other half of the same load: not a wrong load, only
                        # the own code is not in view (a retry can fix it)
                        half = det.box_id
                    elif det.box_id != box.box_id:
                        other = f'{det.box_id} ({det.payload})'
                    else:
                        load = self.detection_to_load(det, self.odom_frame)
                        if load is not None:
                            target.add(load)
                            last_seen = det
                if len(target) >= self.min_detections:
                    return target, last_seen
            self.stop()
            await self.tick()
        if other and len(target) == 0:
            raise HandlingFailure('IDENTITY_MISMATCH',
                                  f'expected {box.box_id}, the load ahead is {other}')
        if unreadable and len(target) == 0:
            raise HandlingFailure('QR_UNREADABLE', 'a QR code is in view but cannot be decoded')
        raise HandlingFailure('BOX_NOT_VISIBLE',
                              f'{box.box_id} not seen within {self.detect_timeout:.0f} s '
                              + (f'(the code of the other half, {half}, is in view) ' if half
                                 else '') + f'(detection messages: {dict(self.seen)})')

    def refine(self, target, box):
        """Add new detections of the box to the target estimate (if there are new detections)."""
        msg, self.detections = self.detections, None
        if msg is None:
            return
        det = self.front_detection(msg, box.box_id)
        if det is not None and det.valid and det.box_id == box.box_id:
            load = self.detection_to_load(det, self.odom_frame)
            if load is not None:
                target.add(load)

    async def drive_to(self, goal_handle, phase, target_fn, gains, reverse=False,
                       stall_check=False, timeout=None, straight_for=0.0, box_id=None):
        """
        Follow the line to the pose from target_fn() (odom frame) until the robot gets to it.

        box_id: the box of a joint load. The robots of a joint load drive this segment in step:
        each says how far it still has to go and the one that is ahead slows down (the load is
        one rigid body on two pairs of forks: it slides when one robot is ahead of the other).

        straight_for: for this distance from the start the robot drives straight (no turning and
        no sideways motion). The forks are in the pallet then: a turn of 3 degrees swings the
        fork tips by 5 cm and they push the pallet (it turned by 4 degrees and moved by 2 cm).
        """
        start = self.pose_in(self.odom_frame)
        if start is None:
            raise HandlingFailure('LOCALIZATION_UNAVAILABLE', 'no odom -> base_footprint')
        dist = abs(line_errors(start, target_fn(), reverse).remaining)
        if dist > self.max_segment:
            raise HandlingFailure('ALIGNMENT_FAILED', f'{phase}: {dist:.2f} m docking segment '
                                  f'exceeds {self.max_segment:.1f} m (not at the staging pose)')
        deadline = self.now() + (timeout or (2.5 * dist / gains.max_speed + 10.0))
        stalled_since, feedback_due, blocked_since = None, 0.0, None
        partners = self.sync.partners(box_id) if box_id else []
        report_due, silent_since, last_tick = 0.0, None, self.now()
        if partners:
            self.sync.drive_begin(box_id, phase)
        while True:
            self.check_cancel(goal_handle)
            robot = self.pose_in(self.odom_frame)
            err = line_errors(robot, target_fn(), reverse)
            if err.remaining <= 0.005:
                self.stop()
                if partners:
                    self.sync.drive_end(box_id, phase)
                return err
            if self.holonomic:
                v, vy, w = holonomic_command(err, gains, reverse, dist - err.remaining)
            else:
                (v, w), vy = approach_command(err, gains, reverse, dist - err.remaining), 0.0
            if dist - err.remaining < straight_for:
                w, vy = 0.0, 0.0
            if partners:
                now = self.now()
                if now >= report_due:
                    report_due = now + 0.1
                    self.sync.drive_report(box_id, phase, err.remaining)
                why = self.sync.board.aborted(partners, now)
                if why:
                    raise HandlingFailure('PARTNER_FAILED', f'partner failed ({why})')
                lead = self.sync.drive_lead(box_id, phase, err.remaining)
                if lead is None:
                    silent_since = silent_since or now
                    if now - silent_since > self.sync_timeout:
                        raise HandlingFailure('PARTNER_FAILED', f'{phase}: the partner is silent')
                    factor = 0.0
                else:
                    silent_since = None
                    factor = slow_factor(lead, self.joint_lead_soft, self.joint_lead_hard)
                if factor < 1.0:
                    deadline += now - last_tick           # waiting for the partner is not slow
                v, vy, w = v * factor, vy * factor, w * factor
                last_tick = now
            rear = self.rear_state() if reverse else 'CLEAR'
            if rear in ('STOP', 'FAULT'):
                # If an obstacle blocks the rear, wait (the safety filter holds the robot). Do not
                # continue. The wait time does not decrease the time limit of the manoeuvre.
                self.stop()
                now = self.now()
                if blocked_since is None:
                    blocked_since = now
                    self.get_logger().warn(f'{phase}: reversing blocked by the rear LiDAR '
                                           f'({self.rear[1].reason}); waiting')
                if now - blocked_since > self.rear_block_timeout:
                    raise HandlingFailure('REAR_BLOCKED', f'{phase}: rear path blocked for '
                                          f'{self.rear_block_timeout:.0f} s '
                                          f'({self.rear[1].reason})')
                deadline += 0.05
                stalled_since = None
                if now >= feedback_due:
                    feedback_due = now + 0.2
                    self.publish_feedback(goal_handle, 'rear_blocked', err)
                await self.tick()
                continue
            if blocked_since is not None:
                self.get_logger().info(f'{phase}: rear path clear after '
                                       f'{self.now() - blocked_since:.1f} s; continuing')
                blocked_since = None
            self.drive(v, w, vy)
            if rear == 'SLOW':
                stalled_since = None             # the speed is low on purpose; this is not a stall
            elif stall_check and self.odom is not None:
                if abs(self.odom.twist.twist.linear.x) < 0.01 and abs(v) > 0.025:
                    stalled_since = stalled_since or self.now()
                    if self.now() - stalled_since > self.stall_time:
                        self.stop()
                        raise HandlingFailure('INSERTION_BLOCKED',
                                              f'{phase}: robot blocked (not moving)')
                else:
                    stalled_since = None
            if self.now() > deadline:
                self.stop()
                raise HandlingFailure('TIMEOUT', f'{phase}: did not reach the target in time')
            if self.now() >= feedback_due:
                feedback_due = self.now() + 0.2
                self.publish_feedback(goal_handle, phase, err)
            await self.tick()

    async def measure_alignment(self, target, box):
        """Wait briefly, add detections while the robot is stationary, return the line errors."""
        await self.sleep(self.align_settle)
        for _ in range(self.align_samples):
            self.refine(target, box)
            await self.tick()
        return line_errors(self.pose_in(self.odom_frame),
                           docking_pose(target.estimate(), self.dock_standoff()))

    async def fine_align(self, goal_handle, line_fn, lateral_tol, heading_tol):
        """
        Remove the small remaining errors in place. The robot does not move along the line.

        It turns about base_footprint until the heading to the line is within heading_tol. A robot
        that can move sideways also removes the lateral error. A differential robot cannot do this.
        """
        deadline = self.now() + 6.0
        while self.now() < deadline:
            self.check_cancel(goal_handle)
            err = line_errors(self.pose_in(self.odom_frame), line_fn())
            turn = abs(err.heading) > heading_tol
            side = self.holonomic and abs(err.lateral) > lateral_tol
            if not turn and not side:
                break
            self.drive(0.0, turn_command(err, self.turn_max_angular) if turn else 0.0,
                       strafe_command(err, self.strafe_speed) if side else 0.0)
            await self.tick()
        self.stop()
        await self.require_stationary(goal_handle)

    def needs_fine_align(self, err, diff_lateral_limit):
        """
        Return True if an in-place correction (not a back-off) removes the error.

        A differential robot corrects only the heading: the lateral error must already be small
        (diff_lateral_limit). A robot that moves sideways also corrects 15 cm of lateral error.
        """
        wrong_heading = abs(err.heading) > self.heading_tol
        wrong_side = self.holonomic and abs(err.lateral) > self.lateral_tol
        if not wrong_heading and not wrong_side:
            return False
        if self.holonomic:
            return abs(err.lateral) <= 0.15 and abs(err.heading) <= math.radians(15.0)
        return abs(err.lateral) <= diff_lateral_limit

    def rear_state(self):
        """Latest rear-safety state. If the report is missing or old, the state is FAULT."""
        if self.rear is None or self.now() - self.rear[0] > 1.0:
            return 'FAULT'
        return self.rear[1].state

    def publish_feedback(self, goal_handle, phase, err=None):
        fb = (PickupLoad.Feedback() if isinstance(goal_handle.request, PickupLoad.Goal)
              else PlaceLoad.Feedback())
        fb.phase = phase
        if err is not None:
            fb.lateral_error = float(err.lateral)
            fb.heading_error_deg = float(math.degrees(err.heading))
            fb.distance_remaining = float(err.remaining)
        goal_handle.publish_feedback(fb)

    def heights(self, surface_height=0.25):
        return fork_heights(self.mission.load, surface_height, self.fork_min_height,
                            self.fork_thickness, self.insert_fork_top,
                            self.transport_clearance, self.place_clearance, self.release_gap)

    def pickup_heights(self, surface_height=0.0):
        return pickup_heights(self.mission.load, surface_height, self.fork_min_height,
                              self.fork_thickness, self.insert_fork_top, self.transport_clearance,
                              self.place_clearance, self.release_gap)

    def limit_dock_to_platform(self, dock, load_pose, face_offset):
        """
        Shorten the insertion into a deck: the mast must stay platform_face_margin from the face.

        The LiDAR measures the front face of the rack (the deck above it is flush with it). The
        map-based dock leaves a gap of about 1 cm, less than the localization error (the same
        rule as in the placement).
        """
        robot = self.pose_in(self.odom_frame)
        face = load_pose.compose(Pose2D(face_offset, 0.0, 0.0))
        expected = robot.relative(face).x - self.lidar_x
        measured = self.platform_face_range()
        if measured is None or abs(measured - expected) > self.face_tol:
            raise HandlingFailure('WRONG_LOCATION', f'platform face expected at {expected:.2f} m, '
                                  f'LiDAR reads {measured}')
        remaining = line_errors(robot, dock).remaining
        room = measured + self.lidar_x - self.platform_reach - self.platform_face_margin
        if remaining > room:
            cut = remaining - room
            dock = dock.compose(Pose2D(-cut, 0.0, 0.0))
            self.get_logger().info(f'insertion shortened by {100 * cut:.1f} cm to keep the mast '
                                   f'{100 * self.platform_face_margin:.0f} cm from the platform '
                                   f'face (LiDAR {measured:.3f} m)')
        return dock

    def dock_standoff(self):
        """Return the base distance from the load center when the forks are fully in the pallet."""
        return self.mission.load.pallet_depth / 2 + self.heel_x + self.heel_gap

    def staging_standoff(self):
        """Return the base distance from the load center at the staging pose of the mission."""
        return (self.mission.load.pallet_depth / 2 + self.mission.staging_gap +
                self.mission.fork_tip_offset)

    def pre_standoff(self):
        """Return the base distance from the load center when the fork tips are at the pallet."""
        return (self.mission.load.pallet_depth / 2 + self.mission.fork_tip_offset +
                self.pre_insert_tip_gap)

    # ------------------------------------------------------------------ pickup

    async def _pickup(self, goal_handle):
        self.busy = True
        self.sync.restart(goal_handle.request.box_id)       # a new try: old failures do not count
        result = PickupLoad.Result()
        log = self.get_logger()
        try:
            try:
                box = self.mission.box(goal_handle.request.box_id)
            except KeyError:
                raise HandlingFailure('INVALID_REQUEST',
                                      f'unknown box {goal_handle.request.box_id!r}')
            if self.fork is not None and self.fork.load_detected:
                raise HandlingFailure('INVALID_REQUEST', f'already carrying a load '
                                      f'({self.fork.estimated_load_kg:.1f} kg on the forks)')
            # A handover gives the transfer station of the box as the pickup of its second
            # leg; empty = the pickup of the mission file.
            pickup_id = goal_handle.request.pickup_id or box.pickup
            if pickup_id not in (box.pickup, box.via):
                raise HandlingFailure('INVALID_REQUEST', f'{box.box_id} is not picked up at '
                                      f'{pickup_id} (its pickup is {box.pickup}'
                                      + (f', its station {box.via}' if box.via else '') + ')')
            surface = self.mission.pickup_surface_height(pickup_id)
            hp = self.pickup_heights(surface)       # from the floor or from a deck of a rack
            await self.ensure_at_staging(goal_handle, self.mission.apart_from_partners(
                box.box_id, self.mission.staging_pose(self.mission.pickups[pickup_id])))
            self.publish_feedback(goal_handle, 'check_stationary')
            await self.require_stationary(goal_handle)
            await self.joint_gate(goal_handle, box.box_id, 'staged')
            self.inject_failure(box.box_id, 'PICKUP')
            self.publish_feedback(goal_handle, 'forks_to_insertion_height')
            await self.set_fork(hp.insert, goal_handle)

            self.publish_feedback(goal_handle, 'identify')
            target, _ = await self.identify(box, goal_handle)
            if target.spread() > 0.10:
                raise HandlingFailure('BOX_NOT_VISIBLE', 'inconsistent QR pose estimates '
                                      f'(spread {target.spread():.2f} m)')
            # Make sure that the box is at the location that the mission gives (map frame).
            try:
                map_odom = self.frame_transform('map', self.odom_frame)
            except TransformException:
                raise HandlingFailure('LOCALIZATION_UNAVAILABLE', 'no map -> odom transform')
            seen = map_odom.compose(target.estimate())
            expected = self.mission.pickups[pickup_id]
            dist = math.hypot(seen.x - expected.x, seen.y - expected.y)
            yaw_err = abs(math.atan2(math.sin(seen.yaw - expected.yaw),
                                     math.cos(seen.yaw - expected.yaw)))
            if dist > self.location_tol or yaw_err > self.location_yaw_tol:
                raise HandlingFailure(
                    'WRONG_LOCATION', f'{box.box_id} seen {dist:.2f} m / '
                    f'{math.degrees(yaw_err):.0f} deg from {pickup_id}')
            log.info(f'{box.box_id} identified at {pickup_id} ({dist * 100:.0f} cm from config)')

            # Align to the pre-insertion pose with the camera. Then compare with the tolerances.
            def refined_pre():
                # add detections while the camera sees the box
                self.refine(target, box)
                return docking_pose(target.estimate(), self.pre_standoff())

            for attempt in range(self.align_retries + 1):
                await self.drive_to(goal_handle, 'align', refined_pre, self.approach_gains)
                err = await self.measure_alignment(target, box)
                log.info(f'alignment attempt {attempt + 1}: lateral {err.lateral * 100:.1f} cm,'
                         f' heading {math.degrees(err.heading):.1f} deg')
                if self.needs_fine_align(err, self.lateral_tol):
                    # Only the heading is wrong (the usual case). Turn in place. A Mecanum robot
                    # also moves sideways. A rearward move and a new approach would take about
                    # ten seconds.
                    await self.fine_align(
                        goal_handle, lambda: docking_pose(target.estimate(), self.dock_standoff()),
                        0.5 * self.lateral_tol, 0.5 * self.heading_tol)
                    err = await self.measure_alignment(target, box)
                    log.info(f'after the turn: lateral {err.lateral * 100:.1f} cm, '
                             f'heading {math.degrees(err.heading):.1f} deg')
                if is_aligned(err, self.lateral_tol, self.heading_tol):
                    break
                if attempt == self.align_retries:
                    raise HandlingFailure(
                        'ALIGNMENT_FAILED', f'lateral {err.lateral * 100:.1f} cm, heading '
                        f'{math.degrees(err.heading):.1f} deg after {attempt + 1} attempts')
                back = self.pose_in(self.odom_frame).compose(Pose2D(-self.retry_backoff, 0.0, 0.0))
                await self.drive_to(goal_handle, 'back_off', lambda: back,
                                    self.reverse_gains, reverse=True)
            result.lateral_error = float(err.lateral)
            result.heading_error_deg = float(math.degrees(err.heading))

            await self.joint_gate(goal_handle, box.box_id, 'aligned')
            # Insertion: straight along the docking line (at this
            # distance, the camera cannot see the QR code).
            dock = docking_pose(target.estimate(), self.dock_standoff())
            if surface > 0.0:
                dock = self.limit_dock_to_platform(
                    dock, target.estimate(),
                    self.mission.pickup_surfaces[pickup_id].face_offset)
            await self.drive_to(goal_handle, 'insert', lambda: dock, self.insert_gains,
                                stall_check=True, box_id=box.box_id)
            await self.require_stationary(goal_handle)
            # The real position of the load on the forks (camera estimate before the insertion +
            # odometry of the insertion). The placement compensates for the insertion depth.
            measured = self.pose_in(self.odom_frame).relative(target.estimate())
            if plausible_load_in_base(measured, self.dock_standoff(), 0.05, 0.20, 0.04,
                                      math.radians(5.0)):
                self.load_in_base = measured
            else:
                log.warn(f'implausible load-on-forks estimate ({measured.x:.3f}, '
                         f'{measured.y:.3f} m); placement will assume nominal insertion')
                self.load_in_base = nominal_load_in_base(self.dock_standoff())
            log.info(f'load on forks: {self.load_in_base.x:.3f} m ahead (nominal '
                     f'{self.dock_standoff():.3f}), {100 * self.load_in_base.y:+.1f} cm lateral')

            await self.joint_gate(goal_handle, box.box_id, 'inserted')
            self.publish_feedback(goal_handle, 'lift')
            await self.set_fork(hp.lift, goal_handle)
            self.publish_feedback(goal_handle, 'verify_load')
            await self.sleep(self.settle_time)
            load_kg = await self.measure_load(self.measure_time)
            result.measured_load_kg = load_kg
            expected_kg = self.mission.box_mass(box.box_id)
            if not load_supported(load_kg, expected_kg, self.load_low, self.load_high):
                # Recoverable: lower the forks and move rearward with no load.
                await self.set_fork(hp.insert, goal_handle)
                staging = docking_pose(target.estimate(), self.staging_standoff())
                await self.drive_to(goal_handle, 'back_out', lambda: staging,
                                    self.reverse_gains, reverse=True, box_id=box.box_id)
                raise HandlingFailure('PICKUP_NOT_VERIFIED', f'lift effort indicates '
                                      f'{load_kg:.1f} kg, expected ~{expected_kg:.0f}')
            log.info(f'pickup verified: {load_kg:.1f} kg on the forks')
            await self.set_loaded(True)
            await self.joint_gate(goal_handle, box.box_id, 'lifted')

            # Move rearward to the staging pose. Nav2 starts from
            # the pose where it stopped the robot.
            staging = docking_pose(target.estimate(), self.staging_standoff())
            await self.drive_to(goal_handle, 'back_out', lambda: staging, self.reverse_gains,
                                reverse=True, box_id=box.box_id)
            if surface > 0.0:
                # the load is out of the rack: carry it low (the forks stayed at the deck height)
                self.publish_feedback(goal_handle, 'lower_for_transport')
                await self.set_fork(hp.transport, goal_handle)
            result.success, result.message = True, f'{box.box_id} picked up ({load_kg:.1f} kg)'
            goal_handle.succeed()
        except HandlingFailure as f:
            self.stop()
            result.success = False
            result.error_code = getattr(PickupLoad.Result, f'ERROR_{f.code}')
            result.message = str(f)
            log.warn(f'pickup failed [{f.code}]: {f}')
            if f.code != 'PARTNER_FAILED':
                self.sync.abort(goal_handle.request.box_id, f'pickup {f.code}')
            goal_handle.canceled() if f.code == 'CANCELED' else goal_handle.abort()
        finally:
            self.stop()
            self.busy = False
        return result

    # ------------------------------------------------------------------ placement

    def platform_face_range(self):
        """Median LiDAR range in front of the robot (+/- 3 deg), or None."""
        scan = self.scan
        if scan is None:
            return None
        r = np.asarray(scan.ranges, float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        sel = r[(np.abs(a) < math.radians(3.0)) & np.isfinite(r)]
        return float(np.median(sel)) if len(sel) else None

    async def _place(self, goal_handle):
        self.busy = True
        self.sync.restart(goal_handle.request.box_id)
        result = PlaceLoad.Result()
        log = self.get_logger()
        req = goal_handle.request
        try:
            dest = self.mission.destinations.get(req.destination_id)
            if dest is None:
                raise HandlingFailure('DESTINATION_INVALID',
                                      f'unknown destination {req.destination_id!r}')
            try:
                box = self.mission.box(req.box_id)
            except KeyError:
                raise HandlingFailure('DESTINATION_INVALID', f'unknown box {req.box_id!r}')
            if dest.dest_id not in (box.destination, box.via):
                raise HandlingFailure('DESTINATION_MISMATCH', f'{box.box_id} belongs at '
                                      f'{box.destination}, not {dest.dest_id}')
            # A transfer station is a marked place on the floor: no platform, so no face to
            # measure. The placement uses the pose of the map and skips the depth correction.
            floor = self.mission.is_floor_destination(dest.dest_id)
            if self.fork is None or not self.fork.load_detected:
                raise HandlingFailure('NOT_CARRYING', 'lift effort shows no load on the forks')
            h = self.heights(dest.surface_height)
            # (a joint load arrives in formation: the true staging pose, not the wider one)
            await self.ensure_at_staging(goal_handle,
                                         self.mission.destination_staging(dest.dest_id))
            await self.require_stationary(goal_handle)
            await self.joint_gate(goal_handle, box.box_id, 'staged')
            self.inject_failure(box.box_id, 'PLACE')
            self.publish_feedback(goal_handle, 'forks_to_placement_height')
            await self.set_fork(h.place_raised, goal_handle)

            try:
                odom_map = self.frame_transform(self.odom_frame, 'map')
            except TransformException:
                raise HandlingFailure('LOCALIZATION_UNAVAILABLE', 'no odom -> map transform')
            dest_load = odom_map.compose(Pose2D(dest.pose.x, dest.pose.y, dest.pose.yaw))
            carried = self.load_in_base or nominal_load_in_base(self.dock_standoff())
            pre, dock = placement_poses(dest_load, carried,
                                        self.pre_standoff() - self.dock_standoff())

            # (a joint load: the robots drive in step, else one pushes the load along the forks)
            await self.drive_to(goal_handle, 'align', lambda: pre, self.approach_gains,
                                box_id=box.box_id)
            await self.sleep(self.align_settle)
            # Make sure that the platform is there: compare the LiDAR
            # range to its front face with the map.
            robot = self.pose_in(self.odom_frame)
            measured = expected = None
            if not floor:
                face = dest_load.compose(Pose2D(dest.face_offset, 0.0, 0.0))
                expected = robot.relative(face).x - self.lidar_x
                measured = self.platform_face_range()
                if measured is None or abs(measured - expected) > self.face_tol:
                    raise HandlingFailure('DESTINATION_NOT_FOUND', f'platform face expected at '
                                          f'{expected:.2f} m, LiDAR reads {measured}')
            # The measured face is also the best measure of the depth error of the localization
            # (AMCL holds a few cm of error where the LiDAR sees few features, for example at the
            # dock ramps): the load must stand where the platform is, not where the map puts it.
            # (not for a joint load: the two robots measure different corrections, but the load
            # is rigid and they drive in step, so a different insertion would push it along)
            depth = 0.0 if floor or self.mission.joint_of(box.box_id) is not None else \
                face_depth_correction(measured, expected, self.face_depth_max,
                                      self.face_depth_min)
            if depth:
                dock = dock.compose(Pose2D(depth, 0.0, 0.0))
                log.info(f'insertion corrected by {100 * depth:+.1f} cm: the platform face is '
                         f'{100 * (measured - expected):+.1f} cm from the map value (LiDAR)')
            err = line_errors(robot, dock)
            log.info(f'placement alignment: lateral {err.lateral * 100:.1f} cm, '
                     f'heading {math.degrees(err.heading):.1f} deg')
            if self.needs_fine_align(err, 2 * self.lateral_tol):
                await self.fine_align(goal_handle, lambda: dock, 0.5 * self.lateral_tol,
                                      0.5 * self.heading_tol)
                await self.sleep(self.align_settle)
                robot = self.pose_in(self.odom_frame)
                err = line_errors(robot, dock)
                log.info(f'after the turn: lateral {err.lateral * 100:.1f} cm, '
                         f'heading {math.degrees(err.heading):.1f} deg')
            if not is_aligned(err, 2 * self.lateral_tol, 2 * self.heading_tol):
                raise HandlingFailure('ALIGNMENT_FAILED', f'lateral {err.lateral * 100:.1f} cm, '
                                      f'heading {math.degrees(err.heading):.1f} deg')
            # The *measured* face also limits the insertion
            # depth. The mast uprights (their front is
            # at platform_reach, below the deck) must stay platform_face_margin from the face.
            # If the dock uses only the map, the gap is approximately 1 cm. This is less than the
            # localization error.
            room = (math.inf if floor else
                    measured + self.lidar_x - self.platform_reach - self.platform_face_margin)
            if err.remaining > room:
                cut = err.remaining - room
                dock = dock.compose(Pose2D(-cut, 0.0, 0.0))
                log.info(f'insertion shortened by {100 * cut:.1f} cm to keep the mast '
                         f'{100 * self.platform_face_margin:.0f} cm from the platform face '
                         f'(LiDAR {measured:.3f} m)')

            await self.joint_gate(goal_handle, box.box_id, 'aligned')
            await self.drive_to(goal_handle, 'insert', lambda: dock, self.insert_gains,
                                stall_check=True, box_id=box.box_id)
            await self.require_stationary(goal_handle)
            end = line_errors(self.pose_in(self.odom_frame), dock)
            log.info(f'placement insertion ended: lateral {end.lateral * 100:.1f} cm, heading '
                     f'{math.degrees(end.heading):.1f} deg, {end.remaining * 100:+.1f} cm to go')

            await self.joint_gate(goal_handle, box.box_id, 'inserted')
            self.publish_feedback(goal_handle, 'lower')
            await self.set_fork(h.release, goal_handle)
            await self.sleep(self.settle_time)
            load_kg = await self.measure_load(self.measure_time)
            if load_kg > self.release_max_kg:
                await self.set_fork(h.place_raised, goal_handle)       # continue to hold it
                raise HandlingFailure('PLACEMENT_NOT_VERIFIED', f'{load_kg:.1f} kg still on the '
                                      'forks after lowering (platform not taking the load)')
            log.info(f'load released ({load_kg:.1f} kg left on the forks)')
            await self.set_loaded(False)
            await self.joint_gate(goal_handle, box.box_id, 'released')

            # Move rearward to the staging pose. At the pre-insertion pose, the fork tips touch the
            # platform face. Nav2 would then start in collision.
            staging = docking_pose(dest_load, self.staging_standoff())
            await self.drive_to(goal_handle, 'retract', lambda: staging, self.reverse_gains,
                                reverse=True, stall_check=True,
                                straight_for=self.retract_straight, box_id=box.box_id)
            # The forks must come out with no load (the robot would pull a caught pallet).
            after_kg = await self.measure_load(self.measure_time)
            if after_kg > self.release_max_kg:
                raise HandlingFailure('PLACEMENT_NOT_VERIFIED', f'{after_kg:.1f} kg on the '
                                      'forks after retracting: the load came back with them')
            # Park at the insertion height (the next pickup starts there). Do not park on the lower
            # hard stop of the lift. In Gazebo, if the joint is on its limit while the robot moves,
            # the joint stays there and the next lift has a timeout (docs/gazebo_setup.md).
            raised = dest.surface_height > self.verify_raised_above
            lowering = None
            if not (raised and dest.camera_verify):
                lowering = await self.start_fork(h.insert)
            if not dest.camera_verify:
                # This destination is not checked by the camera (its option). The lift effort
                # (released, not pulled back) and the LiDAR face check are the checks. The
                # errors are NaN: nobody measured them.
                await self.finish_fork(lowering, goal_handle)
                result.placement_error = float('nan')
                result.placement_yaw_error_deg = float('nan')
                result.success = True
                result.message = (f'{box.box_id} placed at {dest.dest_id} (not verified by the '
                                  'camera: disabled for this destination)')
                log.info(result.message)
                goal_handle.succeed()
                return result
            # Independent check: the camera must now see the box at its destination. On a low
            # platform the forks go down while the camera collects detections. On a high deck
            # the forks stay up (the camera is on the carriage, thus it sees the load there as
            # it sees a load on the floor), then they go down.
            self.publish_feedback(goal_handle, 'verify')
            self.detections = None
            target = None
            try:
                target, _ = await self.identify_at_destination(box, goal_handle)
            except HandlingFailure as own:
                # The camera of this robot cannot see its own QR code (it stands a little off its
                # half of the load, or a person hides it). The load is rigid: if the partner saw
                # its QR code at the right place, the load is there.
                if not await self.sync.wait_verified(box.box_id, self.verify_partner_wait,
                                                     lambda: goal_handle.is_cancel_requested):
                    raise
                log.warn(f'{box.box_id}: {own}; the partner confirmed the load')
            if lowering is None:
                lowering = await self.start_fork(h.insert)
            await self.finish_fork(lowering, goal_handle)
            if target is None:
                result.placement_error = float('nan')
                result.placement_yaw_error_deg = float('nan')
                result.success = True
                result.message = (f'{box.box_id} placed at {dest.dest_id} (confirmed by the '
                                  'camera of the partner, not by its own)')
                log.info(result.message)
                goal_handle.succeed()
                return result
            seen = self.frame_transform('map', self.odom_frame).compose(target.estimate())
            result.placement_error = float(math.hypot(seen.x - dest.pose.x, seen.y - dest.pose.y))
            yaw_err = math.atan2(math.sin(seen.yaw - dest.pose.yaw),
                                 math.cos(seen.yaw - dest.pose.yaw))
            result.placement_yaw_error_deg = float(math.degrees(yaw_err))
            if result.placement_error > self.placement_tol or \
                    abs(yaw_err) > self.placement_yaw_tol:
                raise HandlingFailure(
                    'PLACEMENT_NOT_VERIFIED', f'{box.box_id} seen {result.placement_error:.2f} m'
                    f' / {math.degrees(yaw_err):.1f} deg from {dest.dest_id}')
            self.sync.verified(box.box_id)
            result.success = True
            result.message = (f'{box.box_id} placed at {dest.dest_id} '
                              f'({result.placement_error * 100:.0f} cm from target)')
            log.info(result.message)
            goal_handle.succeed()
        except HandlingFailure as f:
            self.stop()
            result.success = False
            result.error_code = getattr(PlaceLoad.Result, f'ERROR_{f.code}',
                                        PlaceLoad.Result.ERROR_PLACEMENT_NOT_VERIFIED)
            result.message = str(f)
            log.warn(f'placement failed [{f.code}]: {f}')
            if f.code != 'PARTNER_FAILED':
                self.sync.abort(goal_handle.request.box_id, f'placement {f.code}')
            goal_handle.canceled() if f.code == 'CANCELED' else goal_handle.abort()
        finally:
            self.stop()
            self.busy = False
        return result

    async def identify_at_destination(self, box, goal_handle):
        try:
            self.inject_failure(box.box_id, 'VERIFY')
            try:
                return await self.identify(box, goal_handle)
            except HandlingFailure as first:
                if first.code != 'BOX_NOT_VISIBLE':
                    raise
                # The box is down, the robot is still: one more window before the mission
                # fails (a person or the light can hide a QR code for some seconds).
                self.get_logger().warn(f'verification: {first}; trying once more')
                return await self.identify(box, goal_handle)
        except HandlingFailure as f:
            raise HandlingFailure('PLACEMENT_NOT_VERIFIED',
                                  f'box not confirmed at the destination by the camera: {f}')


def main(args=None):
    rclpy.init(args=args)
    node = LoadHandler()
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
