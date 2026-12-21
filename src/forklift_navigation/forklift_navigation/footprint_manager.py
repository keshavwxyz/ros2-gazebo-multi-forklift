"""
Footprint manager: changes the footprint of the local costmap between unloaded and loaded.

Nav2 cannot know that a pallet is on the forks. Thus, the node that changes the load state
(the task manager after a verified pickup or placement) calls /navigation/set_load_state
(std_srvs/SetBool, true = loaded). This node publishes the applicable polygon on the
`footprint` topic of the local costmap. The costmap publishes it again as
published_footprint. The collision monitor and the scan self-filter use that topic. The
node sends the polygon again each second. Thus, a costmap that starts again gets the
correct footprint.

A forklift that carries one big load together with a partner gets a wide footprint (the whole
load and the partner beside it): the task manager publishes the side of the partner on
`navigation/joint_side` (Int8: +1 left, -1 right, 0 none), see `joint_footprint`.
"""

import signal

from forklift_navigation.footprint import active_footprint, circle_footprint, load_footprints
from geometry_msgs.msg import Point32, Polygon
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int8
from std_srvs.srv import SetBool


class FootprintManager(Node):

    def __init__(self):
        super().__init__('footprint_manager')
        path = self.declare_parameter('footprints_file', '').value
        topic = self.declare_parameter('footprint_topic', 'local_costmap/footprint').value
        self.footprints = load_footprints(path)
        for required in ('unloaded', 'loaded'):
            if required not in self.footprints:
                raise ValueError(f'{path}: footprint "{required}" missing')
        self.loaded = False
        self.joint_side = 0
        self.pub = self.create_publisher(Polygon, topic, 10)
        # The global costmap: the polygon of the formation while two forklifts carry one load
        # (the planner "Formation" checks it), else the circle that its planner always had.
        self.global_pub = self.create_publisher(
            Polygon, self.declare_parameter('global_footprint_topic',
                                            'global_costmap/footprint').value, 10)
        self.global_radius = self.declare_parameter('global_radius', 0.66).value
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(Bool, 'navigation/load_state', latched)
        self.create_service(SetBool, 'navigation/set_load_state', self._on_set)
        self.create_subscription(Int8, 'navigation/joint_side', self._on_joint_side, latched)
        self.create_timer(1.0, self._publish)
        self._publish()
        self.get_logger().info(f'footprint manager ready ({path})')

    def _publish(self):
        poly = active_footprint(self.footprints, self.loaded, self.joint_side)
        self.pub.publish(Polygon(points=[Point32(x=float(x), y=float(y)) for x, y in poly]))
        wide = poly if self.joint_side else circle_footprint(self.global_radius)
        self.global_pub.publish(Polygon(points=[Point32(x=float(x), y=float(y))
                                                for x, y in wide]))
        self.state_pub.publish(Bool(data=self.loaded))

    def _on_joint_side(self, msg):
        if msg.data != self.joint_side:
            self.joint_side = msg.data
            self.get_logger().info('footprint: ' + (
                f'load with a partner on the {"left" if msg.data > 0 else "right"}'
                if msg.data else 'no partner'))
            self._publish()

    def _on_set(self, request, response):
        changed = request.data != self.loaded
        self.loaded = request.data
        self._publish()
        state = 'loaded' if self.loaded else 'unloaded'
        response.success = True
        response.message = f'footprint {state}' + ('' if changed else ' (unchanged)')
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FootprintManager()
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
        # During a SIGINT shutdown, rclpy can raise an exception from a context that is partly
        # removed (for example, when it takes a message). Only exceptions that occur while ROS
        # runs are real failures.
        if rclpy.ok():
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # a second Ctrl-C must not stop the cleanup
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
