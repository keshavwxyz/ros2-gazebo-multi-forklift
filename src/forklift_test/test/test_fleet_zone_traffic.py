"""
Tier-2 integration test: two robots work at neighbouring places (zone traffic).

The racks_pick mission has the pickups on the west rack and the destination SHELF_01 in the same
aisle, 2.2 m apart. Their zones (circles of 2.0 m) overlap, and a robot on the way to the rack
crosses the zone of SHELF_01. The coordinator must settle every meeting with ONE decision:
the robot with the priority goes on, the other waits (or leaves), and the decision does not
change while the two robots are in each other's way. Before this was solved, the coordinator
paused and resumed the robots in turns every 1-3 s (a cyclic wait that it broke again and
again); in Gazebo a robot that placed a pallet at that time left it 67 cm off its target.

The test counts the pauses of each fake robot and the zone conflicts that the coordinator
publishes. The fake robots drive along straight lines (forklift_1 at 0.5 m/s,
forklift_2 at 1 m/s) and need 15 s for a pickup or a placement, thus the robots meet
while one of them works.
"""

import os
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory

MISSION = os.path.join(get_package_share_directory('forklift_task_manager'), 'config',
                       'warehouse_mission_racks_pick.yaml')
# The fake robots read the mission file when they are imported. The variable is set only for
# the imports (below): it must not stay in the environment of the other test modules that
# pytest collects after this one.
_PREVIOUS_MISSION = os.environ.get('FORKLIFT_MISSION_FILE')
os.environ['FORKLIFT_MISSION_FILE'] = MISSION

from forklift_interfaces.action import RunMission  # noqa: E402
from forklift_interfaces.msg import ConflictEvent, FleetStatus  # noqa: E402
from forklift_test.fake_fleet import FakeRobot  # noqa: E402
import launch  # noqa: E402
from launch.substitutions import PathJoinSubstitution  # noqa: E402
import launch_ros.actions  # noqa: E402
from launch_ros.substitutions import FindPackageShare  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.asserts  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

if _PREVIOUS_MISSION is None:
    os.environ.pop('FORKLIFT_MISSION_FILE', None)
else:
    os.environ['FORKLIFT_MISSION_FILE'] = _PREVIOUS_MISSION

HOME = {'forklift_1': (-6.0, 0.0), 'forklift_2': (5.0, 0.0)}


@pytest.mark.launch_test
def generate_test_description():
    coordinator = launch_ros.actions.Node(
        package='forklift_fleet', executable='fleet_coordinator', output='screen',
        additional_env={'FORKLIFT_MISSION_FILE': MISSION},
        parameters=[PathJoinSubstitution([FindPackageShare('forklift_fleet'), 'config',
                                          'fleet.yaml']),
                    {'use_sim_time': False, 'heartbeat_timeout': 2.0, 'ack_timeout': 2.0,
                     'ack_retries': 1, 'comm_cooldown': 25.0, 'reservation_ttl': 5.0,
                     'deadlock_timeout': 8.0, 'deadlock_window': 4.0,
                     'record_dir': tempfile.mkdtemp(prefix='fleet_zone_test_')}])
    return launch.LaunchDescription([coordinator, launch_testing.actions.ReadyToTest()])


class TestZoneTraffic(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('zone_tester')
        cls.robots = {rid: FakeRobot(cls.node, rid, *HOME[rid], speed=1.0) for rid in HOME}
        cls.conflicts = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(ConflictEvent, '/fleet/conflicts',
                                     lambda m: cls.conflicts.append(m), 200)
        cls.node.create_subscription(FleetStatus, '/fleet/status', lambda m: None, latched)
        cls.fleet_run = ActionClient(cls.node, RunMission, '/fleet/run')
        cls.executor = MultiThreadedExecutor(num_threads=8)
        cls.executor.add_node(cls.node)
        threading.Thread(target=cls.executor.spin, daemon=True).start()
        assert cls.fleet_run.wait_for_server(timeout_sec=30.0)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_until(self, predicate, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if predicate():
                return True
            time.sleep(0.1)
        return False

    def run_fleet(self, box_ids, timeout):
        send = self.fleet_run.send_goal_async(RunMission.Goal(box_ids=list(box_ids)))
        self.assertTrue(self.wait_until(send.done, 10.0))
        handle = send.result()
        self.assertTrue(handle.accepted)
        res = handle.get_result_async()
        self.assertTrue(self.wait_until(res.done, timeout), 'fleet mission did not end')
        return res.result().result

    def test_neighbouring_places_are_served_without_ping_pong(self):
        time.sleep(3.0)                       # the heartbeats arrive
        for r in self.robots.values():
            r.handling = 15.0                 # a pickup or a placement takes about 15-25 s
        self.robots['forklift_1'].speed = 0.5  # the high-lift robot is slow
        started = time.time()
        result = self.run_fleet(['BOX_G', 'BOX_H', 'BOX_I'], timeout=300.0)
        took = time.time() - started
        self.assertTrue(result.success, result.message)
        self.assertEqual(sorted(result.boxes_delivered), ['BOX_G', 'BOX_H', 'BOX_I'])
        pauses = {rid: r.pause_calls for rid, r in self.robots.items()}
        zone = [c for c in self.conflicts if c.type == 'ZONE']
        print(f'\nZONE_TRAFFIC took {took:.0f} s, pauses {pauses}, zone conflict messages '
              f'{len(zone)}, all conflicts {len(self.conflicts)}')
        # one decision for each meeting: a few pauses, not a pause and resume every 1-3 s
        self.assertLessEqual(max(pauses.values()), 6, f'robots were paused again and again: '
                             f'{pauses}')
        self.assertLessEqual(len(zone), 12, 'the zone conflicts flip between the robots')
        self.assertLess(took, 250.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
