"""
Fleet agent: robot side of the coordination protocol (one for each forklift, in its namespace).

The agent publishes fleet/robot_status (forklift_interfaces/RobotStatus) at 2 Hz. This is
the heartbeat. It uses only the estimates and reports of the robot: AMCL pose (map frame),
EKF speed, mission-manager state, fork load sensing, rear-LiDAR safety state and the next
metres of the Nav2 plan. The commands come from the coordinator through the interfaces of
the robot (mission/run action, mission/pause and mission/resume services, Nav2 actions).
The agent itself never moves the robot.

The agent also publishes fleet/peer_obstacles (sensor_msgs/PointCloud2, map frame, 5 Hz). It
adds the points of fleet/keepout (from the coordinator: a zone that this robot must go around).
These points fill the outline of each other robot (body and fork tines) at the pose that
the robot gives in its heartbeat. The two Nav2 costmaps use this cloud as an extra marking
source (robot.launch.py adds it when the fleet agent runs). The tines are below the two
LiDAR scan planes. Without this cloud, the costmap of a robot sees a different robot only
by its chassis, 1.4 m behind the fork tips. (In Gazebo, two forklifts that moved head-on
touched fork tip to fork tip.) When the peer moves away, the LiDAR rays of the robot clear
the old points. A heartbeat is a maximum of approximately 0.5 s old. Thus, the agent makes
the outline larger by `peer_margin` plus the speed of the peer multiplied by `peer_latency`.
"""

import math
import signal

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from forklift_fleet.humans import (carried_load_circles, detect_humans, load_circles,
                                   scan_points)
from forklift_fleet.pullover import ClearanceMap
from forklift_interfaces.msg import ForkState, MissionStatus, RobotStatus, SafetyStatus
from forklift_task_manager.mission_config import default_mission_path, load_mission
from geometry_msgs.msg import Point, Pose, PoseArray, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

ROBOT_STATE = {
    'INITIALIZE': 'TASK_ASSIGNED', 'CHECK_SYSTEMS': 'TASK_ASSIGNED',
    'LOCALIZE': 'TASK_ASSIGNED', 'SELECT_NEXT_BOX': 'TASK_ASSIGNED',
    'NAVIGATE_TO_PICKUP': 'NAVIGATING_TO_PICKUP',
    'DETECT_AND_IDENTIFY_BOX': 'PICKING', 'APPROACH_BOX': 'PICKING',
    'ALIGN_FORKS': 'PICKING', 'PICKUP': 'PICKING', 'VERIFY_PICKUP': 'PICKING',
    'NAVIGATE_TO_DESTINATION': 'NAVIGATING_TO_DESTINATION',
    'ALIGN_FOR_PLACEMENT': 'PLACING', 'PLACE_BOX': 'PLACING', 'VERIFY_PLACEMENT': 'PLACING',
    'UPDATE_MISSION_STATE': 'PLACING', 'RETURN_HOME': 'RETURNING',
    'PAUSED': 'PAUSED', 'EMERGENCY_STOP': 'PAUSED',
}
RUNNING = set(ROBOT_STATE)
ACTIVE_GOAL = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
               GoalStatus.STATUS_CANCELING)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# Robot outline as rectangles in base_footprint (x0, x1, half-width): chassis + wheels +
# rear LiDAR housing, and the fork tines (footprints.yaml, forklift_params.yaml).
OUTLINE = ((-1.23, 0.41, 0.61), (0.41, 1.38, 0.28))


def outline_points(x, y, yaw, margin=0.1, ahead=0.0, spacing=0.1):
    """Points that fill a robot outline (larger by `margin`, longer to the front by `ahead`)."""
    pts = []
    for x0, x1, h in OUTLINE:
        lo, hi, w = x0 - margin, x1 + margin + ahead, h + margin
        xs = np.linspace(lo, hi, int(math.ceil((hi - lo) / spacing)) + 1)
        ys = np.linspace(-w, w, int(math.ceil(2 * w / spacing)) + 1)
        gx, gy = np.meshgrid(xs, ys)
        pts.append(np.stack([gx.ravel(), gy.ravel()], axis=1))
    local = np.concatenate(pts)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * local[:, 0] - s * local[:, 1],
                     y + s * local[:, 0] + c * local[:, 1]], axis=1)


def path_ahead(poses, x, y, length=6.0, spacing=0.25):
    """Decrease the points of a Nav2 plan, for `length` metres from the point nearest to (x, y)."""
    pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
    if not pts:
        return []
    i0 = min(range(len(pts)), key=lambda i: math.dist(pts[i], (x, y)))
    out, travelled, since = [pts[i0]], 0.0, 0.0
    for a, b in zip(pts[i0:], pts[i0 + 1:]):
        step = math.dist(a, b)
        travelled += step
        since += step
        if travelled > length:
            break
        if since >= spacing:
            out.append(b)
            since = 0.0
    return out


NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
             'velocity_smoother', 'collision_monitor']
ACTIVE_STATE_ID = 3                     # lifecycle_msgs/State.PRIMARY_STATE_ACTIVE


def nav_stack_ready(states, nodes=NAV_NODES):
    """Return True if every Nav2 node is known to be active (`states`: node -> bool)."""
    return all(states.get(n) is True for n in nodes)


def systems_alive(now, odom_time, fork_time, max_age=3.0):
    """Return True if odometry and fork state arrive (the controllers of the robot run)."""
    return now - odom_time <= max_age and now - fork_time <= max_age


def needs_nomotion_update(covariance, linear, angular, limit, still=0.02):
    """Return True if the robot stands and the AMCL cloud is wider than `limit` (m^2)."""
    return (max(covariance[0], covariance[7]) > limit and math.hypot(*linear) < still
            and abs(angular) < still)


class FleetAgent(Node):

    def __init__(self):
        super().__init__('fleet_agent')
        self.robot_id = self.declare_parameter('robot_id', 'forklift').value
        self.max_pos_var = self.declare_parameter('max_position_variance', 0.25).value
        # AMCL updates its particles only when the robot moves. A robot that stands with a
        # spread cloud (a short move at the start with a person in the scan: variance 0.24 m^2,
        # LOCALIZE failed 3 times in 130 s) gets an update without motion each second.
        self.refine_var = self.declare_parameter('refine_position_variance', 0.04).value
        self.nomotion = self.create_client(Empty, 'request_nomotion_update')
        self.base_frame = self.declare_parameter('frame_prefix', '').value + 'base_footprint'
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mission = self.amcl = self.odom = self.fork = self.rear = self.plan = None
        self.plan_time = 0.0
        self.nav_active = False
        self.latched = latched
        self.subscribe_latched()
        self.create_timer(10.0, self._watchdog)
        self.odom_rx = self.fork_rx = -1e9
        self.create_subscription(Odometry, 'odometry/filtered', self._on_odom, 10)
        self.create_subscription(ForkState, 'fork/state', self._on_fork, 10)
        self.create_subscription(SafetyStatus, 'safety/rear_status',
                                 lambda m: setattr(self, 'rear', m), 10)
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                 self._on_nav_status, 10)
        self.pub = self.create_publisher(RobotStatus, 'fleet/robot_status', 10)
        # The Nav2 nodes: a goal that arrives before they are active is rejected. A lost response
        # does not change the last known state (the service responses can be lost under load).
        self.nav_nodes = list(self.declare_parameter('nav_nodes', NAV_NODES).value)
        self.nav_states, self.nav_pending = {}, {}
        self.nav_clients = {n: self.create_client(GetState, f'{n}/get_state')
                            for n in self.nav_nodes}
        self.create_timer(1.0, self._poll_nav_stack)
        self.create_timer(0.5, self.publish)
        self.create_timer(1.0, self._refine_localization)
        # Outlines of the other robots for the costmaps of this robot.
        self.peer_margin = self.declare_parameter('peer_margin', 0.10).value
        self.peer_latency = self.declare_parameter('peer_latency', 0.5).value
        self.peer_timeout = self.declare_parameter('peer_timeout', 3.0).value
        self.peers = {}
        for peer in self.declare_parameter('peers', ['']).value:
            if peer and peer != self.robot_id:
                self.create_subscription(RobotStatus, f'/{peer}/fleet/robot_status',
                                         lambda m: self.peers.__setitem__(
                                             m.robot_id, (self.now(), m)), 10)
        self.peer_pub = self.create_publisher(PointCloud2, 'fleet/peer_obstacles', 10)
        # keep-out areas that the coordinator gives to this robot (a zone that it must go around)
        self.keepout = (0.0, np.zeros((0, 2)))
        self.keepout_timeout = self.declare_parameter('keepout_timeout', 3.0).value
        self.create_subscription(PointCloud2, 'fleet/keepout', self._on_keepout, 10)
        self.create_timer(0.2, self.publish_peers)
        # People: person-sized clusters of the scan that the map and the other robots do not
        # explain (humans.py). The coordinator merges them and keeps the robots away from them.
        self.humans_on = self.declare_parameter('detect_humans', True).value
        self.lidar_x = self.declare_parameter('lidar_x', 0.25).value
        self.cmap = None
        if self.humans_on:
            try:
                self.cmap = ClearanceMap.from_yaml(self.declare_parameter(
                    'map_yaml', get_package_share_directory('forklift_navigation')
                    + '/maps/warehouse.yaml').value)
            except Exception as exc:                   # no map: no person detection
                self.get_logger().warn(f'person detection off: {exc}')
        # the places of the joint loads (a wide load is not a person)
        self.load_places = []
        self.joint_parts = set()
        try:
            mission = load_mission(self.declare_parameter('mission_file', '').value
                                   or default_mission_path())
            self.joint_parts = {b for jl in mission.joint_loads for b in jl.parts}
            for jl in mission.joint_loads:
                for lay in (mission.joint_layout(jl), mission.joint_destination_layout(jl)):
                    self.load_places += load_circles(lay.pose.x, lay.pose.y, lay.pose.yaw,
                                                     lay.span)
        except Exception as exc:
            self.get_logger().warn(f'no places of joint loads: {exc}')
        self.get_logger().info(f'joint loads: parts {sorted(self.joint_parts) or "none"}, '
                               f'{len(self.load_places)} circles at their places')
        self.human_pub = self.create_publisher(PoseArray, 'fleet/humans', 10)
        self.human_next = 0.0
        self.create_subscription(LaserScan, 'scan_filtered', self._on_scan,
                                 qos_profile_sensor_data)
        self.get_logger().info(f'fleet agent for {self.robot_id}: '
                               f'{self.resolve_topic_name("fleet/robot_status")}')

    def subscribe_latched(self):
        self.mission_sub = self.create_subscription(
            MissionStatus, 'mission/status', lambda m: setattr(self, 'mission', m),
            self.latched)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', lambda m: setattr(self, 'amcl', m),
            self.latched)

    def _watchdog(self):
        """Subscribe again to latched topics that sent no data (one match was missed)."""
        if self.mission is None or self.amcl is None:
            self.get_logger().warn('mission/status or amcl_pose not received yet: '
                                   're-subscribing')
            self.destroy_subscription(self.mission_sub)
            self.destroy_subscription(self.amcl_sub)
            self.subscribe_latched()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_plan(self, msg):
        self.plan, self.plan_time = msg, self.now()

    def _on_nav_status(self, msg):
        self.nav_active = any(s.status in ACTIVE_GOAL for s in msg.status_list)

    def _on_odom(self, msg):
        self.odom, self.odom_rx = msg, self.now()

    def _on_fork(self, msg):
        self.fork, self.fork_rx = msg, self.now()

    def _poll_nav_stack(self):
        for name, client in self.nav_clients.items():
            if not client.service_is_ready():
                continue
            if self.now() - self.nav_pending.get(name, -10.0) < 5.0:
                continue                # the last request is still open
            self.nav_pending[name] = self.now()
            client.call_async(GetState.Request()).add_done_callback(
                lambda fut, n=name: self._on_nav_state(n, fut))

    def _on_nav_state(self, name, future):
        self.nav_pending.pop(name, None)
        try:
            self.nav_states[name] = future.result().current_state.id == ACTIVE_STATE_ID
        except Exception:               # no result: keep the last known state
            pass

    def publish(self):
        s = RobotStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'map'
        s.robot_id = self.robot_id
        m = self.mission
        mission_state = m.state if m is not None else 'IDLE'
        s.mission_state = mission_state
        s.mission_running = mission_state in RUNNING
        s.nav_active = self.nav_active
        s.nav_ready = nav_stack_ready(self.nav_states, self.nav_nodes)
        s.systems_ready = systems_alive(self.now(), self.odom_rx, self.fork_rx)
        s.state = ROBOT_STATE.get(mission_state, 'IDLE')
        if m is not None:
            s.current_box_id = m.current_box_id if s.mission_running else ''
            s.current_destination_id = m.current_destination_id if s.mission_running else ''
            s.boxes_delivered = list(m.boxes_delivered)
            s.boxes_picked = list(m.boxes_picked)
            s.failure_reason = m.failure_reason
        # Pose: TF map -> base (AMCL correction + EKF: current, high rate). The localization
        # quality comes from the AMCL covariance when its pose message is available.
        try:
            t = self.tf.lookup_transform('map', self.base_frame, Time())
            s.x, s.y = float(t.transform.translation.x), float(t.transform.translation.y)
            s.yaw = float(yaw_of(t.transform.rotation))
            have_tf = True
        except TransformException:
            have_tf = False
        if self.amcl is not None:
            c = self.amcl.pose.covariance
            s.localized = have_tf and bool(c[0] < self.max_pos_var and c[7] < self.max_pos_var)
        else:
            s.localized = have_tf
        if self.odom is not None:
            v = self.odom.twist.twist.linear
            s.speed = float(math.hypot(v.x, v.y))
        s.carrying = bool(self.fork is not None and self.fork.load_detected)
        if mission_state == 'MISSION_FAILED' and s.carrying:
            s.state = 'FAULT'
        if self.rear is not None:
            s.rear_state, s.rear_nearest = self.rear.state, float(self.rear.nearest_obstacle)
        if self.plan is not None and self.nav_active and self.now() - self.plan_time < 5.0:
            s.path_ahead = [Point(x=x, y=y) for x, y in
                            path_ahead(self.plan.poses, s.x, s.y)]
        self.pub.publish(s)

    def _on_scan(self, msg):
        if self.cmap is None or self.now() < self.human_next:
            return
        self.human_next = self.now() + 0.2
        try:
            t = self.tf.lookup_transform('map', self.base_frame, Time())
        except TransformException:
            return
        pose = (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))
        # the other robots (body and forks) explain the points near them
        exclude = list(self.load_places)
        # (the mission state, not the load sensor: a half of the load of 20 kg is near its limit)
        box = self.mission.current_box_id if self.mission is not None else ''
        if box in self.joint_parts and box in self.mission.boxes_picked \
                and box not in self.mission.boxes_delivered:
            exclude += carried_load_circles(pose)       # the joint load in front of the forks
            self.get_logger().info('carrying a joint load: its area is not a person',
                                   throttle_duration_sec=30.0)
        for stamp, m in self.peers.values():
            if self.now() - stamp <= self.peer_timeout:
                for d in (-1.2, -0.6, 0.0, 0.6, 1.2, 1.8, 2.4):
                    exclude.append((m.x + d * math.cos(m.yaw), m.y + d * math.sin(m.yaw), 1.0))
        pts = scan_points(list(msg.ranges), msg.angle_min, msg.angle_increment, pose,
                          self.lidar_x, max(msg.range_min, 0.3), min(msg.range_max, 10.0))
        found = detect_humans(pts, self.cmap, exclude)
        if found:
            self.get_logger().info(
                'person-sized cluster at ' + ', '.join(f'({x:.1f}, {y:.1f})' for x, y in found)
                + f' seen from ({pose[0]:.1f}, {pose[1]:.1f}, {pose[2]:.2f})',
                throttle_duration_sec=5.0)
        out = PoseArray(header=Header(frame_id='map', stamp=self.get_clock().now().to_msg()))
        for x, y in found:
            out.poses.append(Pose(position=Point(x=float(x), y=float(y), z=0.0)))
        self.human_pub.publish(out)

    def _on_keepout(self, msg):
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        self.keepout = (self.now(), np.asarray(xyz, dtype=float).reshape(-1, 2))

    def _refine_localization(self):
        """Ask AMCL for an update without motion while the robot stands and the cloud is wide."""
        if self.amcl is None or self.odom is None or not self.nomotion.service_is_ready():
            return
        v = self.odom.twist.twist
        if needs_nomotion_update(self.amcl.pose.covariance, (v.linear.x, v.linear.y),
                                 v.angular.z, self.refine_var):
            self.nomotion.call_async(Empty.Request())

    def publish_peers(self):
        pts = [outline_points(m.x, m.y, m.yaw, self.peer_margin, m.speed * self.peer_latency)
               for t, m in self.peers.values()
               if m.localized and self.now() - t <= self.peer_timeout]
        if self.keepout[1].size and self.now() - self.keepout[0] <= self.keepout_timeout:
            pts.append(self.keepout[1])          # the costmap treats a zone like a peer
        xy = np.concatenate(pts) if pts else np.zeros((0, 2))
        cloud = np.column_stack([xy, np.full(len(xy), 0.1)]).astype(np.float32)
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        self.peer_pub.publish(point_cloud2.create_cloud_xyz32(header, cloud))


def main(args=None):
    rclpy.init(args=args)
    node = FleetAgent()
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
