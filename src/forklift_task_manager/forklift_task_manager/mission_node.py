"""
Mission manager: does the three-box mission with the state machine in mission_fsm.py.

Interfaces:
  action  /mission/run      forklift_interfaces/RunMission (cancel = stop the mission)
  service /mission/pause    std_srvs/Trigger   (delayed during pickup / placement)
  service /mission/resume   std_srvs/Trigger
  topic   /estop            std_msgs/Bool      (true = emergency stop; twist_mux also locks
                                                the motion with it; resume needs /estop false)
  topic   /mission/status   forklift_interfaces/MissionStatus (2 Hz and at each change)

The data that each state uses (only data from the robot, never the ground truth of the simulator):
  INITIALIZE       action servers: Nav2, /handling/pickup, /handling/place, /fork/set_height
  CHECK_SYSTEMS    new data on /scan, /imu/data,
  /odometry/filtered, /fork/state, QR detector output
  LOCALIZE         /amcl_pose covariance below the limits and TF map -> base_footprint
  NAVIGATE_*       Nav2 NavigateToPose to the staging poses from the mission configuration
  DETECT_AND_...   a valid QR detection for the selected box: its *decoded* destination
                   becomes the task (the node never uses the configured destination directly)
  PICKUP/PLACE_BOX the load-handling skills (forklift_control/load_handler.py)
  RETURN_HOME      Nav2 to the configured home pose
Each state has a timeout. At the end of the mission, the
node also writes the mission record as JSON.
"""

import datetime
import json
import math
import os
import signal

from forklift_interfaces.action import PickupLoad, PlaceLoad, RunMission, SetForkHeight
from forklift_interfaces.msg import ForkState, MissionStatus, QrDetectionArray
from forklift_task_manager.joint_carry import (follower_command, FollowGains, relative,
                                               slow_factor, tracking_error, turn_command, wrap)
from forklift_task_manager.joint_sync import JointSync
from forklift_task_manager.mission_config import default_mission_path, load_mission
from forklift_task_manager.mission_fsm import (MANIPULATION, Mission, Outcome,
                                               PICKUP_PHASES, PLACE_PHASES, S)
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Int8, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

STATUS_SUCCEEDED = 4                 # action_msgs/GoalStatus


def error_names(result_type):
    """Map the ERROR_* constants of an action Result to their names (without the prefix)."""
    return {getattr(result_type, k): k[len('ERROR_'):]
            for k in dir(result_type) if k.startswith('ERROR_')}


# Sensors that CHECK_SYSTEMS uses: key -> (topic, type, QoS).
SENSORS = {
    'scan': ('scan', LaserScan, qos_profile_sensor_data),
    'imu': ('imu/data', Imu, qos_profile_sensor_data),
    'odom': ('odometry/filtered', Odometry, 10),
    'fork': ('fork/state', ForkState, 10),
    'qr': ('perception/qr_detections', QrDetectionArray, 10),
}


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.mission = load_mission(p('mission_file', '') or default_mission_path())
        self.retries = {s.value: p(f'retries.{s.value}', 0) for s in (
            S.INITIALIZE, S.CHECK_SYSTEMS, S.LOCALIZE, S.NAVIGATE_TO_PICKUP,
            S.DETECT_AND_IDENTIFY_BOX, S.PICKUP, S.NAVIGATE_TO_DESTINATION, S.PLACE_BOX,
            S.RETURN_HOME)}
        self.server_timeout = p('server_timeout', 60.0)
        self.sensor_timeout = p('sensor_timeout', 10.0)
        self.localize_timeout = p('localize_timeout', 20.0)
        self.max_pos_var = p('max_position_variance', 0.05)      # m^2
        self.max_yaw_var = p('max_yaw_variance', 0.05)           # rad^2
        self.detect_window = p('detect_window', 6.0)
        self.nav_timeout = p('navigation_timeout', 400.0)
        # Nav2 speed (percent of the normal speed) for a box of a joint load. At the normal speed
        # (1.0 / 1.3 m/s since 2026-12-13) the leader stopped 10 cm and 4 deg off its staging
        # pose, and its camera could not decode the QR code (BOX_NOT_VISIBLE in most carry runs).
        # With the speeds from before (0.8 / 1.0 m/s, 80 %), 10 of 10 runs worked.
        self.joint_speed_percent = p('joint_navigation_speed_percent', 80.0)
        # The same for any robot that carries a load (on the forks): a pallet can slide at the full
        # speed with hard stops (big_out, 2026-12-18: a load fell from the forks of forklift_1 on a
        # long drive with people about). An empty robot drives at the full speed.
        self.loaded_speed_percent = p('loaded_navigation_speed_percent', 80.0)
        self.skill_timeout = p('skill_timeout', 400.0)
        self.retry_delay = p('retry_delay', 2.0)
        self.record_dir = os.path.expanduser(p('record_dir', '~/.ros/forklift_missions'))
        self.autostart = p('autostart', False)
        self.base_frame = p('frame_prefix', '') + 'base_footprint'
        self.robot_id = p('robot_id', '')

        self.last_msg = {}
        self.detections = None
        self.amcl = None
        self.estop = False
        self.fsm = None
        self.leg = 0                     # handover: the leg of the current run (0 = all of it)
        self.substate = ''
        self.interrupted_manipulation = False
        self._tick = Future()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        self.sensor_subs = {}
        for key in SENSORS:
            self.subscribe_sensor(key)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 lambda m: setattr(self, 'amcl', m), latched)
        self.create_subscription(Bool, 'estop', self._on_estop, 10)
        self.status_pub = self.create_publisher(MissionStatus, 'mission/status', latched)
        # tells the load handler to move the forks during the navigation
        self.prepare_pub = self.create_publisher(String, 'handling/prepare', 10)
        # the speed limit of Nav2 (controller_server of the same namespace; 0.0 = no limit)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pickup = ActionClient(self, PickupLoad, 'handling/pickup')
        self.place = ActionClient(self, PlaceLoad, 'handling/place')
        self.lift = ActionClient(self, SetForkHeight, 'fork/set_height')
        self.pickup_errors = error_names(PickupLoad.Result)
        self.place_errors = error_names(PlaceLoad.Result)

        self.create_service(Trigger, 'mission/pause', self._on_pause)
        self.create_service(Trigger, 'mission/resume', self._on_resume)
        ActionServer(self, RunMission, 'mission/run', execute_callback=self._on_run,
                     goal_callback=self._on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.sync = JointSync(self, self.mission)         # joint loads: the partner's points
        # Joint carry (docs/two_robot_carry.md): the leader publishes its pose and speed, the
        # follower keeps its place in the frame of the leader and publishes its error.
        self.carry_flag = ''                # leader: '' | ready | carry | done | abort
        self.joint_in = None                # follower: (time, pose, twist, flag) of the leader
        self.joint_error_in = None          # leader: (time, error of the follower in m)
        self.joint_offset = None            # follower: its pose in the frame of the leader
        self.odom_msg = None
        self.follow_gains = FollowGains(p('carry_kp', 1.5), p('carry_kyaw', 2.0),
                                        p('carry_max_speed', 0.6), p('carry_max_turn', 0.6))
        self.carry_turn_rate = p('carry_turn_rate', 0.25)       # rad/s, the turn of the load
        # The speed of Nav2 (FollowPath.desired_linear_vel) while the leader carries the load: the
        # follower must keep up (at 0.8 m/s it fell 0.8 m behind and pulled its forks out).
        self.carry_speed = p('carry_speed', 0.3)
        # The global planner of a normal drive (SmacPlanner2D) takes the robot as a circle. With a
        # wide load and a partner beside it the leader uses the planner `carry_planner`
        # (SmacPlannerHybrid: it checks the polygon of the whole formation at each heading, the
        # global costmap has that polygon then). An empty name keeps the planner of the
        # normal drive. The BT of Nav2 takes the planner from the topic `planner_selector`.
        self.carry_planner = p('carry_planner', 'Formation')
        self.normal_planner = p('normal_planner', 'GridBased')
        # SmacPlannerHybrid wants the inflation radius of the global costmap to be at least the
        # circumscribed radius of the footprint (2.4 m for the formation), else it logs an error
        # at each plan and checks the footprint more slowly.
        self.carry_inflation = p('carry_inflation', 2.5)        # m
        self.normal_inflation = p('normal_inflation', 1.2)      # m (nav2_params.yaml)
        self.retry_wait = p('retry_wait', 20.0)                 # s: time for a failed leader
        self.clear_distance = p('joint_clear_distance', 1.2)    # m: the follower moves away
        self.clear_speed = p('joint_clear_speed', 0.25)         # m/s
        self.normal_speed = p('normal_speed', 0.8)
        self.nav_params = self.create_client(SetParameters, 'controller_server/set_parameters')
        self.planner_params = self.create_client(SetParameters,
                                                 'global_costmap/global_costmap/set_parameters')
        self.planner_pub = self.create_publisher(String, 'planner_selector', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel/approach', 10)
        self.joint_pub = self.create_publisher(Odometry, '/fleet/joint_pose', 10)
        self.error_pub = self.create_publisher(Float32, '/fleet/joint_error', 10)
        self.create_subscription(Odometry, '/fleet/joint_pose', self._on_joint_pose, 10)
        self.create_subscription(Float32, '/fleet/joint_error', self._on_joint_error, 10)
        self.create_timer(0.05, self._publish_joint_pose)
        self.joint_active = None
        self.rear_joint_pub = self.create_publisher(
            Bool, 'rear_safety/joint',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.joint_side = None
        self.joint_side_pub = self.create_publisher(
            Int8, 'navigation/joint_side',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.5, self._publish_rear_joint)
        self.create_timer(0.05, self._on_tick)
        self.create_timer(0.5, self.publish_status)
        if self.autostart:
            self._autostart_timer = self.create_timer(1.0, self._start_once)
        self.get_logger().info(
            f'mission_manager ready: {len(self.mission.box_ids)} boxes '
            f'({", ".join(self.mission.box_ids)}); action /mission/run')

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

    def _on_detections(self, msg):
        self.detections = msg
        self.last_msg['qr'] = self.now()

    @property
    def running(self):
        return self.fsm is not None and not self.fsm.finished

    def _on_goal(self, _goal):
        if self.running:
            self.get_logger().warn('rejecting mission goal: a mission is already running')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _start_once(self):
        self._autostart_timer.cancel()
        if not self.running:
            self.executor.create_task(self.run_mission([], None))

    # ------------------------------------------------------------------ operator inputs

    def _on_pause(self, _req, res):
        if not self.running:
            res.success, res.message = False, 'no mission running'
        else:
            self.fsm.interrupt('pause')
            res.success = True
            res.message = ('pause deferred until the current manipulation completes'
                           if self.fsm.pause_pending else 'paused')
            self.get_logger().info(f'mission: {res.message}')
            self.publish_status()
        return res

    def _on_resume(self, _req, res):
        if self.running and self.fsm.pause_pending:
            self.fsm.pause_pending = False              # the delayed pause did not occur
            res.success, res.message = True, 'pending pause cancelled'
            self.get_logger().info(f'mission: {res.message}')
        elif not self.running or self.fsm.state not in (S.PAUSED, S.EMERGENCY_STOP):
            res.success, res.message = False, 'mission is not paused or stopped'
        elif self.estop:
            res.success, res.message = False, 'emergency stop still engaged (/estop true)'
        else:
            state = self.fsm.resume(self.interrupted_manipulation)
            self.interrupted_manipulation = False
            res.success = state != S.MISSION_FAILED
            res.message = (f'resumed: {state.value}' if res.success
                           else self.fsm.record.failure_reason)
            self.get_logger().info(f'mission: {res.message}')
            self.publish_status()
        return res

    def _on_estop(self, msg):
        if msg.data and not self.estop:
            self.get_logger().error('EMERGENCY STOP engaged')
            if self.running:
                self.fsm.interrupt('estop')
                self.publish_status()
        elif not msg.data and self.estop:
            self.get_logger().warn('emergency stop released; call /mission/resume to continue')
        self.estop = msg.data

    # ------------------------------------------------------------------ status / record

    def publish_status(self):
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.fsm is None:
            msg.state = S.IDLE.value
        else:
            rec = self.fsm.record
            msg.state = self.fsm.state.value
            if self.substate and self.fsm.state in MANIPULATION | {
                    S.NAVIGATE_TO_PICKUP, S.NAVIGATE_TO_DESTINATION}:
                msg.state = self.substate
            msg.current_box_id = self.fsm.current_box
            msg.current_destination_id = self.fsm.current_destination
            msg.boxes_detected = list(rec.boxes_detected)
            msg.boxes_picked = list(rec.boxes_picked)
            msg.boxes_delivered = list(rec.boxes_delivered)
            msg.boxes_failed = list(rec.boxes_failed)
            msg.boxes_total = rec.boxes_total
            msg.paused = self.fsm.state in (S.PAUSED, S.EMERGENCY_STOP)
            msg.mission_complete = self.fsm.state == S.MISSION_COMPLETE
            msg.failure_reason = rec.failure_reason
        self.status_pub.publish(msg)

    def write_record(self, started, box_ids):
        rec = self.fsm.record
        data = {'started_ros_time': started, 'ended_ros_time': self.now(),
                'final_state': self.fsm.state.value, 'success': self.fsm.success,
                'boxes': box_ids, 'tasks_from_qr': rec.tasks,
                'detected': rec.boxes_detected, 'picked': rec.boxes_picked,
                'delivered': rec.boxes_delivered, 'failed': rec.boxes_failed,
                'failure_reason': rec.failure_reason,
                'events': [{'state': s, 'outcome': o} for s, o in rec.events]}
        try:
            os.makedirs(self.record_dir, exist_ok=True)
            name = datetime.datetime.now().strftime('mission_%Y%m%d_%H%M%S.json')
            path = os.path.join(self.record_dir, name)
            with open(path, 'w') as f:
                json.dump(data, f, indent=2)
            self.get_logger().info(f'mission record written to {path}')
        except OSError as e:
            self.get_logger().warn(f'could not write the mission record: {e}')

    # ------------------------------------------------------------------ mission loop

    async def _on_run(self, goal_handle):
        return await self.run_mission(list(goal_handle.request.box_ids), goal_handle,
                                      goal_handle.request.skip_return_home,
                                      int(goal_handle.request.leg))

    async def run_mission(self, box_ids, goal_handle, skip_return_home=False, leg=0):
        unknown = [b for b in box_ids if b not in self.mission.box_ids]
        box_ids = box_ids or list(self.mission.box_ids)
        # Handover: the fleet coordinator gives one leg of a box to this robot (1 = to the
        # transfer station, 2 = from the station to the destination). 0 = the whole trip.
        self.leg = leg
        bad = [b for b in box_ids if b not in unknown and leg > len(self.mission.legs(b))]
        if bad:
            unknown += [f'{b} (no leg {leg})' for b in bad]
        self.fsm = Mission(box_ids, self.retries, return_home=not skip_return_home)
        self.substate = ''
        self.interrupted_manipulation = False
        started = self.now()
        if unknown:
            self.fsm.state = S.MISSION_FAILED
            self.fsm.record.failure_reason = f'unknown box ids: {", ".join(unknown)}'
        else:
            self.fsm.start()
            self.get_logger().info(f'mission started: {", ".join(box_ids)}')
        while not self.fsm.finished:
            if goal_handle is not None and goal_handle.is_cancel_requested:
                self.fsm.cancel('mission cancelled by the operator')
                break
            state = self.fsm.state
            if state in (S.PAUSED, S.EMERGENCY_STOP):
                await self.tick()
                continue
            self.substate = ''
            self.publish_status()
            self.send_feedback(goal_handle)
            outcome = await self.execute(state, goal_handle)
            if self.fsm.state != state or self.fsm.finished:
                # Interrupted (pause / emergency stop / cancel): discard the result. After resume,
                # the state runs again from its start.
                if state in MANIPULATION and self.fsm.state == S.EMERGENCY_STOP:
                    self.interrupted_manipulation = True
                continue
            if goal_handle is not None and goal_handle.is_cancel_requested:
                continue
            if outcome.code == 'INTERRUPTED' and state not in MANIPULATION:
                # A pause and its resume came one after the other (a robot that gives way to
                # the other one is paused and resumed within 0.1 s): the state was left and
                # entered again while the action was cancelled, so the check above did not see
                # the interruption. This is not a failure of the state: run it again.
                self.get_logger().info(f'{state.value} was interrupted and resumed: again')
                continue
            new = self.fsm.advance(outcome)
            if outcome.ok:
                self.get_logger().info(f'{state.value} -> {new.value}')
            else:
                self.get_logger().warn(
                    f'{state.value} failed ({outcome.code}: {outcome.message}) -> {new.value}')
                if new == state:
                    await self.sleep(self.retry_delay)   # let temporary causes go away
        self.substate = ''
        self.publish_status()
        rec = self.fsm.record
        summary = (f'{self.fsm.state.value}: delivered {len(rec.boxes_delivered)}/'
                   f'{rec.boxes_total} ({", ".join(rec.boxes_delivered) or "none"})')
        if rec.failure_reason:
            summary += f'; {rec.failure_reason}'
        if self.fsm.success:           # one call site for each severity (rclpy requirement)
            self.get_logger().info(summary)
        else:
            self.get_logger().error(summary)
        self.write_record(started, box_ids)
        result = RunMission.Result(success=self.fsm.success,
                                   boxes_delivered=list(rec.boxes_delivered),
                                   boxes_failed=list(rec.boxes_failed), message=summary)
        if goal_handle is not None:
            if self.fsm.state == S.CANCELED:
                goal_handle.canceled()
            elif self.fsm.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        return result

    def send_feedback(self, goal_handle):
        if goal_handle is None:
            return
        fb = RunMission.Feedback(state=self.substate or self.fsm.state.value,
                                 current_box_id=self.fsm.current_box,
                                 boxes_delivered_count=len(self.fsm.record.boxes_delivered),
                                 boxes_total=self.fsm.record.boxes_total)
        goal_handle.publish_feedback(fb)

    def interrupted(self, state, goal_handle):
        return (self.fsm.state != state or
                (goal_handle is not None and goal_handle.is_cancel_requested))

    async def execute(self, state, goal_handle):
        handler = {
            S.INITIALIZE: self.do_initialize, S.CHECK_SYSTEMS: self.do_check_systems,
            S.LOCALIZE: self.do_localize, S.SELECT_NEXT_BOX: self.do_instant,
            S.NAVIGATE_TO_PICKUP: self.do_nav_pickup,
            S.DETECT_AND_IDENTIFY_BOX: self.do_identify, S.PICKUP: self.do_pickup,
            S.NAVIGATE_TO_DESTINATION: self.do_nav_destination, S.PLACE_BOX: self.do_place,
            S.UPDATE_MISSION_STATE: self.do_instant, S.RETURN_HOME: self.do_return_home,
        }[state]
        return await handler(state, goal_handle)

    # ------------------------------------------------------------------ states

    async def do_instant(self, _state, _goal_handle):
        return Outcome(True)

    async def do_initialize(self, state, goal_handle):
        clients = {'Nav2 navigate_to_pose': self.nav, 'handling/pickup': self.pickup,
                   'handling/place': self.place, 'fork/set_height': self.lift}
        deadline = self.now() + self.server_timeout
        while True:
            missing = [n for n, c in clients.items() if not c.server_is_ready()]
            if not missing:
                return Outcome(True)
            if self.now() > deadline:
                return Outcome(False, 'SYSTEMS_UNAVAILABLE',
                               'action servers not available: ' + ', '.join(missing))
            if self.interrupted(state, goal_handle):
                return Outcome(False, 'INTERRUPTED')
            await self.sleep(0.5)

    def subscribe_sensor(self, key):
        topic, msg_type, qos = SENSORS[key]
        if key in self.sensor_subs:
            self.destroy_subscription(self.sensor_subs[key])
        if key == 'qr':
            cb = self._on_detections
        else:
            def cb(m, key=key):
                self.last_msg[key] = self.now()
                if key == 'odom':
                    self.odom_msg = m
        self.sensor_subs[key] = self.create_subscription(msg_type, topic, cb, qos)

    async def do_check_systems(self, state, goal_handle):
        t0 = self.now()
        while True:
            stale = [key for key in SENSORS if self.last_msg.get(key, -1.0) < t0]
            if not stale:
                return Outcome(True)
            if self.now() - t0 > self.sensor_timeout:
                # In a large graph, discovery can miss a publisher (this occurred with two robots).
                # Subscribe again. Thus, the new try gets a new match.
                for key in stale:
                    self.subscribe_sensor(key)
                return Outcome(False, 'SENSOR_UNAVAILABLE',
                               'no data on ' + ', '.join(SENSORS[k][0] for k in stale))
            if self.interrupted(state, goal_handle):
                return Outcome(False, 'INTERRUPTED')
            await self.tick()

    async def do_localize(self, state, goal_handle):
        deadline = self.now() + self.localize_timeout
        why = 'no /amcl_pose'
        while self.now() < deadline:
            if self.interrupted(state, goal_handle):
                return Outcome(False, 'INTERRUPTED')
            if self.amcl is not None:
                c = self.amcl.pose.covariance
                if c[0] > self.max_pos_var or c[7] > self.max_pos_var:
                    why = f'position variance too high ({c[0]:.3f}, {c[7]:.3f} m^2)'
                elif c[35] > self.max_yaw_var:
                    why = f'yaw variance too high ({c[35]:.3f} rad^2)'
                else:
                    try:
                        self.tf.lookup_transform('map', self.base_frame, Time())
                        return Outcome(True)
                    except TransformException:
                        why = 'no map -> base_footprint transform'
            await self.sleep(0.2)
        return Outcome(False, 'LOCALIZATION_FAILED', why)

    def prepare_forks(self, command):
        self.prepare_pub.publish(String(data=command))

    def current_leg(self, box=None):
        """Return the leg of the box that this run carries out (the whole trip if leg is 0)."""
        return self.mission.leg(box or self.fsm.current_box, getattr(self, 'leg', 0))

    def leg_destination(self, box=None):
        """
        Where this leg puts the load down.

        The QR label of the box names its final destination, and the robot follows the label
        (the configuration can be out of date). On the first leg of a handover the load goes
        to the transfer station instead; no label names it.
        """
        leg = self.current_leg(box)
        if not leg.final:
            return leg.destination_id
        return self.fsm.current_destination or leg.destination_id

    async def do_nav_pickup(self, state, goal_handle):
        box = self.fsm.current_box
        self.prepare_forks(f'pickup:{self.current_leg(box).pickup_id}')
        self.sync.restart(box)                       # a new try: old failures do not count
        self.joint_offset = None                     # a new pickup: a new place beside the leader
        if self.sync.partners(box) and not self.mission.is_joint_leader(box):
            # The follower (it can move sideways) comes after the leader: a forklift with long
            # forks turns on the spot only where nothing stands within 1.7 m.
            why = await self.sync.gate(box, 'leader_staged', self.nav_timeout,
                                       lambda: self.interrupted(state, goal_handle))
            if why == 'cancelled':
                return Outcome(False, 'INTERRUPTED')
            if why:
                return Outcome(False, 'PARTNER_FAILED', why)
        out = await self.navigate(
            self.mission.apart_from_partners(
                box, self.mission.leg_pickup_staging(box, getattr(self, 'leg', 0))),
            state, goal_handle)
        if out.ok and self.mission.is_joint_leader(box):
            self.sync.announce(box, 'leader_staged')
        return out

    # ------------------------------------------------------------------ joint carry

    def map_pose(self):
        """Return (x, y, yaw) of the robot in the map frame, or None."""
        try:
            tf = self.tf.lookup_transform('map', self.base_frame, Time())
        except TransformException:
            return None
        q = tf.transform.rotation
        return (tf.transform.translation.x, tf.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def drive(self, vx, vy, wz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        self.cmd_pub.publish(msg)

    def _publish_joint_pose(self):
        """Leader: tell the follower where it is and how it moves (20 Hz)."""
        pose = self.map_pose() if self.carry_flag else None
        if pose is None:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = self.carry_flag
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = (math.sin(pose[2] / 2),
                                                                    math.cos(pose[2] / 2))
        if self.odom_msg is not None:
            msg.twist.twist = self.odom_msg.twist.twist
        self.joint_pub.publish(msg)

    def _publish_rear_joint(self):
        """Tell the rear safety filter that the partner of a joint load stands beside the robot."""
        if self.fsm is None:
            return
        active = bool(self.fsm.current_box and self.sync.partners(self.fsm.current_box)
                      and self.fsm.state in (S.NAVIGATE_TO_PICKUP, S.DETECT_AND_IDENTIFY_BOX,
                                             S.PICKUP, S.NAVIGATE_TO_DESTINATION, S.PLACE_BOX))
        if active != self.joint_active:
            self.joint_active = active
            self.rear_joint_pub.publish(Bool(data=active))
        side = self.partner_side_now() if active else 0
        if side is not None and side != self.joint_side:
            self.joint_side = side
            self.joint_side_pub.publish(Int8(data=side))

    def partner_side_now(self):
        """
        Return +1 if the partner is on the left of this robot, -1 on the right.

        The load is one rigid body: the place of the partner in the frame of this robot is the
        same at the pickup and after the load has turned, so the places at the pickup tell it.
        """
        box = self.fsm.current_box
        return 1 if self.side_of_partner(box) > 0 else -1

    def _on_joint_pose(self, msg):
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        self.joint_in = (self.now(), (msg.pose.pose.position.x, msg.pose.pose.position.y,
                                      2 * math.atan2(q.z, q.w)),
                         (tw.linear.x, tw.linear.y, tw.angular.z), msg.child_frame_id)

    def _on_joint_error(self, msg):
        self.joint_error_in = (self.now(), float(msg.data))

    def follower_error(self):
        """Leader: the error of the follower in m (infinite if it says nothing)."""
        if self.joint_error_in is None or self.now() - self.joint_error_in[0] > 1.0:
            return float('inf')
        return self.joint_error_in[1]

    def side_of_partner(self, box):
        """Return the y of the partner in the frame of this robot at the pickup (m)."""
        mine = self.mission.pickup_staging(box)
        other = self.mission.pickup_staging(self.sync.partners(box)[0])
        return relative((mine.x, mine.y, mine.yaw), (other.x, other.y, other.yaw))[1]

    async def set_nav_speed(self, speed):
        """Set the cruise speed of the Nav2 controller (m/s)."""
        if not self.nav_params.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('controller_server/set_parameters not available: speed kept')
            return
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(speed))
        request = SetParameters.Request(
            parameters=[Parameter(name='FollowPath.desired_linear_vel', value=value)])
        await self.nav_params.call_async(request)

    async def select_planner(self, name, inflation):
        """Tell the BT of Nav2 which global planner to use, and set the inflation radius (m)."""
        if not name:
            return
        self.planner_pub.publish(String(data=name))
        self.get_logger().info(f'global planner: {name}')
        if not self.planner_params.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('global_costmap set_parameters not available: inflation kept')
            return
        request = SetParameters.Request(parameters=[Parameter(
            name='inflation_layer.inflation_radius', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(inflation)))])
        result = await self.planner_params.call_async(request)
        if not all(r.successful for r in result.results):
            self.get_logger().warn(f'inflation radius {inflation:.2f} m: refused')

    async def lead_carry(self, box, staging, state, goal_handle):
        """Leader: turn the load about its centre, then drive it to the destination."""
        self.carry_flag = 'ready'
        why = await self.sync.gate(box, 'carry_ready', self.nav_timeout,
                                   lambda: self.interrupted(state, goal_handle))
        if why:
            self.carry_flag = '' if why == 'cancelled' else 'abort'
            return Outcome(False, 'INTERRUPTED' if why == 'cancelled' else 'PARTNER_FAILED', why)
        self.carry_flag = 'carry'
        out = await self.turn_load(box, staging.yaw, 0.03, state, goal_handle, 'the turn')
        if out is not None:
            return out
        await self.set_nav_speed(self.carry_speed)
        await self.select_planner(self.carry_planner, self.carry_inflation)
        try:
            out = await self.navigate(staging, state, goal_handle,
                                      hold_when=lambda: self.follower_error() > 0.40,
                                      resume_when=lambda: self.follower_error() < 0.15)
        finally:
            await self.set_nav_speed(self.normal_speed)
            await self.select_planner(self.normal_planner, self.normal_inflation)
        if out.ok:
            # Nav2 ends within its yaw tolerance (up to 8 degrees): the two robots would have to
            # correct that one by one at the platform, which twists the rigid load on the forks.
            # The leader trims the heading of the whole load here instead.
            trim = await self.turn_load(box, staging.yaw, 0.015, state, goal_handle,
                                        'the heading trim')
            if trim is not None:
                return trim
        self.carry_flag = 'done' if out.ok else ('' if out.code == 'INTERRUPTED' else 'abort')
        return out

    async def turn_load(self, box, yaw, tolerance, state, goal_handle, what):
        """Leader: turn the load about its centre to `yaw`; return an Outcome on a failure."""
        side = -self.side_of_partner(box) / 2          # y of the leader in the frame of the centre
        deadline = self.now() + self.nav_timeout
        while True:
            pose = self.map_pose()
            if self.interrupted(state, goal_handle) or pose is None:
                self.drive(0.0, 0.0, 0.0)
                return Outcome(False, 'INTERRUPTED')
            if self.now() > deadline:
                self.drive(0.0, 0.0, 0.0)
                self.carry_flag = 'abort'
                return Outcome(False, 'TIMEOUT', f'{what} of the load did not end in time')
            error = wrap(yaw - pose[2])
            v, w = turn_command(error, side, self.carry_turn_rate, tolerance=tolerance,
                                scale=slow_factor(self.follower_error()))
            if abs(error) < tolerance:
                self.drive(0.0, 0.0, 0.0)
                return None
            self.drive(v, 0.0, w)
            await self.tick()

    async def follow_carry(self, box, state, goal_handle):
        """Follower: keep the place in the frame of the leader until the leader is there."""
        # The place stays the same in a retry: after a failure the robots can stand some
        # decimetres off it (the load slides on the forks), and a place measured then would
        # make that the new normal. It is forgotten at the success and at a new pickup.
        return await self._follow_carry(box, state, goal_handle)

    async def _follow_carry(self, box, state, goal_handle):
        started = self.now()
        deadline = started + self.nav_timeout
        done_at = None
        live = False        # the leader has shown a flag of this try (not the one of the last try)
        announced = False
        while True:
            if self.interrupted(state, goal_handle):
                self.drive(0.0, 0.0, 0.0)
                return Outcome(False, 'INTERRUPTED')
            if self.now() > deadline:
                self.drive(0.0, 0.0, 0.0)
                return Outcome(False, 'TIMEOUT', 'the leader did not arrive in time')
            mine, msg = self.map_pose(), self.joint_in
            if mine is None or msg is None or self.now() - msg[0] > 1.0 or not msg[3]:
                self.drive(0.0, 0.0, 0.0)
                await self.tick()
                continue
            _, leader, twist, flag = msg
            live = live or flag != 'abort'
            # An 'abort' that the leader published before this try (its last failure) is not
            # news: the follower waits for the leader to start again (the flag then changes).
            # A leader that does not start again within 20 s has given up.
            if flag == 'abort' and (live or self.now() - started > self.retry_wait):
                self.drive(0.0, 0.0, 0.0)
                self.sync.withdraw(box, 'carry_ready')
                return Outcome(False, 'PARTNER_FAILED', 'the leader of the load stopped')
            if flag == 'abort':
                self.drive(0.0, 0.0, 0.0)
                await self.tick()
                continue
            if self.joint_offset is None:
                # the place of the follower: where it stands now beside the leader (at rest)
                off = relative(leader, mine)
                if not (0.9 <= abs(off[1]) <= 1.5 and abs(off[0]) < 0.5):
                    return Outcome(False, 'PARTNER_FAILED',
                                   f'the robots do not stand side by side (offset {off[0]:.2f}, '
                                   f'{off[1]:.2f} m)')
                self.joint_offset = off
                self.get_logger().info(f'carry: place in the frame of the leader '
                                       f'({off[0]:.2f}, {off[1]:.2f} m, {off[2]:.2f} rad)')
            if not announced:
                announced = True
                self.sync.announce(box, 'carry_ready')
            err = tracking_error(leader, self.joint_offset, mine)
            self.error_pub.publish(Float32(data=float(err)))
            vx, vy, wz = follower_command(leader, twist, self.joint_offset, mine,
                                          self.follow_gains)
            self.drive(vx, vy, wz)
            if flag == 'done':
                done_at = done_at if done_at is not None else self.now()
                if err < 0.04 or self.now() - done_at > 4.0:
                    self.drive(0.0, 0.0, 0.0)
                    self.sync.withdraw(box, 'carry_ready')
                    self.joint_offset = None
                    return Outcome(True)
            await self.tick()

    async def do_nav_destination(self, state, goal_handle):
        dest = self.leg_destination()
        if dest not in self.mission.destinations:
            return Outcome(False, 'DESTINATION_INVALID', f'{dest!r} is not configured')
        self.prepare_forks(f'place:{dest}')
        box = self.fsm.current_box
        self.sync.restart(box)
        if not self.sync.partners(box):
            return await self.navigate(self.mission.destination_staging(dest), state,
                                       goal_handle)
        if self.mission.is_joint_leader(box):
            return await self.lead_carry(box, self.mission.destination_staging(dest), state,
                                         goal_handle)
        return await self.follow_carry(box, state, goal_handle)

    async def do_return_home(self, state, goal_handle):
        return await self.navigate(self.mission.home, state, goal_handle)

    def limit_speed_for(self, box):
        """
        Limit the speed of Nav2 for a joint load or for a robot that carries a load.

        The limit is removed for an empty robot (0.0 is "no limit" for Nav2).
        """
        joint = bool(box) and self.mission.joint_of(box) is not None
        carrying = self.fsm is not None and self.fsm.carrying
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = True
        if joint:
            msg.speed_limit = float(self.joint_speed_percent)
        elif carrying:
            msg.speed_limit = float(self.loaded_speed_percent)
        else:
            msg.speed_limit = 0.0
        self.speed_limit_pub.publish(msg)

    async def navigate(self, pose, state, goal_handle, hold_when=None, resume_when=None):
        """Drive to the pose with Nav2; `hold_when` stops it until `resume_when` is true."""
        self.limit_speed_for(self.fsm.current_box)
        goal = NavigateToPose.Goal(pose=PoseStamped())
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = pose.x, pose.y
        goal.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        deadline = self.now() + self.nav_timeout
        while True:
            while resume_when is not None and not resume_when():
                if self.interrupted(state, goal_handle) or self.now() > deadline:
                    break
                await self.tick()
            status, _result = await self.run_action(
                self.nav, goal, max(1.0, deadline - self.now()), state, goal_handle,
                hold=hold_when)
            if status != 'HELD':
                break
        if status is None:
            return Outcome(False, 'INTERRUPTED')
        if status == 'TIMEOUT':
            return Outcome(False, 'TIMEOUT', f'navigation exceeded {self.nav_timeout:.0f} s')
        if status != STATUS_SUCCEEDED:
            return Outcome(False, 'NAVIGATION_FAILED',
                           f'Nav2 ended with status {status} going to '
                           f'({pose.x:.2f}, {pose.y:.2f})')
        return Outcome(True)

    async def do_identify(self, state, goal_handle):
        """Read the QR code of the box. The decoded destination becomes the task."""
        box = self.fsm.current_box
        t0 = self.now()
        seen_other, seen_half, unreadable = '', '', ''
        joint = self.mission.joint_of(box)
        partners = [b for b in joint.parts if b != box] if joint is not None else []
        while self.now() - t0 < self.detect_window:
            if self.interrupted(state, goal_handle):
                return Outcome(False, 'INTERRUPTED')
            msg, self.detections = self.detections, None
            for det in (msg.detections if msg is not None else []):
                if not det.valid:
                    unreadable = det.rejection_reason or 'undecodable'
                elif det.box_id == box:
                    self.get_logger().info(f'QR {det.payload!r}: task {box} -> '
                                           f'{det.destination_id}')
                    return Outcome(True, destination_id=det.destination_id, box_id=box)
                elif det.box_id in partners:
                    seen_half = det.box_id          # the other half of the same load
                else:
                    seen_other = det.box_id
            await self.tick()
        if seen_other:
            return Outcome(False, 'IDENTITY_MISMATCH',
                           f'expected {box} at its pickup, QR reads {seen_other}')
        if unreadable:
            return Outcome(False, 'QR_UNREADABLE', unreadable)
        return Outcome(False, 'BOX_NOT_VISIBLE', f'no QR code for {box} at its pickup'
                       + (f' (only the code of the other half, {seen_half})' if seen_half
                          else ''))

    async def do_pickup(self, state, goal_handle):
        goal = PickupLoad.Goal(box_id=self.fsm.current_box,
                               pickup_id=self.current_leg().pickup_id)
        out = await self.run_skill(self.pickup, goal, PICKUP_PHASES, self.pickup_errors,
                                   state, goal_handle)
        if self.mission.is_joint_leader(self.fsm.current_box):
            self.sync.withdraw(self.fsm.current_box, 'leader_staged')
        return out

    async def do_place(self, state, goal_handle):
        goal = PlaceLoad.Goal(box_id=self.fsm.current_box,
                              destination_id=self.leg_destination())
        out = await self.run_skill(self.place, goal, PLACE_PHASES, self.place_errors,
                                   state, goal_handle)
        if out.ok or out.code != 'INTERRUPTED':
            self.carry_flag = ''                     # the carry of a joint load is over
        if out.ok and self.sync.partners(goal.box_id):
            await self.separate(goal.box_id, state, goal_handle)
        return out

    async def separate(self, box, state, goal_handle):
        """
        After the release: the follower moves sideways, away from the leader (best effort).

        The robots stand 1.2 m apart, side by side, and each has to go home on the side of the
        other one. The differential leader cannot turn there (its rear swings into the partner)
        and cannot reverse (the partner is beside its rear), so both blocked each other for
        minutes. The Mecanum follower makes room first; the leader waits for it.
        """
        gone = lambda: self.interrupted(state, goal_handle)       # noqa: E731
        if not self.mission.is_joint_leader(box):
            side = self.partner_side_now()
            start = self.map_pose()
            deadline = self.now() + 2.5 * self.clear_distance / self.clear_speed + 10.0
            while side is not None and start is not None and not gone():
                pose = self.map_pose()
                if pose is None or self.now() > deadline:
                    break
                if math.hypot(pose[0] - start[0], pose[1] - start[1]) >= self.clear_distance:
                    break
                self.drive(0.0, -side * self.clear_speed, 0.0)    # away from the partner
                await self.tick()
            self.drive(0.0, 0.0, 0.0)
        why = await self.sync.gate(box, 'separated', 60.0, gone)
        if why:
            self.get_logger().warn(f'{box}: separation: {why} (the mission goes on)')

    async def run_skill(self, client, goal, phases, errors, state, goal_handle):
        def on_feedback(fb):
            sub = phases.get(fb.feedback.phase, '')
            if sub and sub != self.substate:
                self.substate = sub
                self.publish_status()
                self.send_feedback(goal_handle)
        status, result = await self.run_action(client, goal, self.skill_timeout, state,
                                               goal_handle, on_feedback)
        if status is None:
            return Outcome(False, 'INTERRUPTED')
        if status == 'TIMEOUT':
            # The skill was cancelled before its end: the load state is not known now.
            return Outcome(False, 'LOAD_STATE_UNKNOWN',
                           f'skill exceeded {self.skill_timeout:.0f} s')
        if result is not None and result.success:
            return Outcome(True, message=result.message)
        code = errors.get(result.error_code, 'UNKNOWN') if result is not None else 'UNKNOWN'
        msg = result.message if result is not None else f'status {status}'
        return Outcome(False, code, msg)

    async def run_action(self, client, goal, timeout, state, goal_handle, feedback=None,
                         hold=None):
        """
        Send an action goal and wait for its result. Cancel the goal if an interruption occurs.

        Return (status, result). status None = interrupted,
        'TIMEOUT' = the time limit was exceeded, 'HELD' = `hold()` became true (goal cancelled).
        """
        if not client.wait_for_server(timeout_sec=5.0):
            return -1, None
        handle = await client.send_goal_async(goal, feedback_callback=feedback)
        if not handle.accepted:
            return -2, None
        result_future = handle.get_result_async()
        deadline = self.now() + timeout
        while not result_future.done():
            held = hold is not None and hold()
            if self.interrupted(state, goal_handle) or self.now() > deadline or held:
                timed_out = self.now() > deadline
                await handle.cancel_goal_async()
                end = self.now() + 30.0
                while not result_future.done() and self.now() < end:
                    await self.tick()
                if held and not timed_out and not self.interrupted(state, goal_handle):
                    return 'HELD', None
                return ('TIMEOUT' if timed_out else None), None
            await self.tick()
        res = result_future.result()
        return res.status, res.result


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        # Some messages cause an rclpy error. This occurred in the two-robot graph:
        # 'Unable to convert call argument' (RuntimeError). The feedback of an action client can
        # give 'Unable to convert function return value' (TypeError), also while the launch
        # stops the node. Discard the message and continue.
        while rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except (RuntimeError, TypeError) as exc:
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
