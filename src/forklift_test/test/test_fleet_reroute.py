"""
Tier-2 integration test: a robot that must give way goes around the zone, or waits.

One fake robot places a load at SHELF_01 (it works in the zone of the shelf). The other robot
is idle and far from home. The way home leads through the zone of SHELF_01. The coordinator
gives way to the robot that works there (strict priority, one decision):

  1 a route exists      the coordinator gives the zone to the robot as a keep-out area
                        (fleet/keepout, a disc of points). The fake robot goes around it like
                        Nav2 with the keep-out points in the costmap: it is NOT paused, the
                        conflict is resolved as "route around the zone", and it gets home.
  2 no route            the fake robot ignores the keep-out area (it drives straight on, like a
                        Nav2 that finds no other plan). After `reroute_timeout` the coordinator
                        makes it wait (its home goal is cancelled). It goes on when the other
                        robot has left the zone, and it gets home.
"""

import tempfile
import threading
import time
import unittest

from forklift_interfaces.action import RunMission
from forklift_interfaces.msg import ConflictEvent
from forklift_test.fake_fleet import FakeRobot
import launch
from launch.substitutions import PathJoinSubstitution
import launch_ros.actions
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

HOME = {'forklift_1': (-6.0, 0.0), 'forklift_2': (5.0, 0.0)}
# Where the idle robot is put so that the way home crosses the zone of SHELF_01 (-3, 4, r 2),
# more than reroute_stop_distance (2.2 m) from its edge (3.4 m and 2.8 m)
START = {'forklift_1': (2.0, 5.9), 'forklift_2': (-7.8, 3.5)}


@pytest.mark.launch_test
def generate_test_description():
    coordinator = launch_ros.actions.Node(
        package='forklift_fleet', executable='fleet_coordinator', output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('forklift_fleet'), 'config',
                                          'fleet.yaml']),
                    {'use_sim_time': False, 'heartbeat_timeout': 2.0, 'ack_timeout': 2.0,
                     'ack_retries': 1, 'reservation_ttl': 5.0, 'reroute_timeout': 4.0,
                     'home_wait_radius': 0.0,
                     'record_dir': tempfile.mkdtemp(prefix='fleet_reroute_test_')}])
    return launch.LaunchDescription([coordinator, launch_testing.actions.ReadyToTest()])


class TestReroute(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('reroute_tester')
        cls.robots = {rid: FakeRobot(cls.node, rid, *HOME[rid], speed=1.0) for rid in HOME}
        cls.conflicts = []
        cls.node.create_subscription(ConflictEvent, '/fleet/conflicts',
                                     lambda m: cls.conflicts.append(m), 200)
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

    def scenario(self, avoid):
        """Return (worker, mover, result): the mover is put in the way while the worker places."""
        for rid, r in self.robots.items():
            r.x, r.y = HOME[rid]
            r.handling, r.speed, r.avoid, r.pause_calls, r.resume_calls = 8.0, 1.0, avoid, 0, 0
            # the state of the last scenario (the coordinator counts a box in boxes_delivered
            # as delivered)
            r.picked.clear()
            r.delivered.clear()
            r.goals.clear()
            r.carrying = r.paused = False
            r.state, r.mission_state = 'IDLE', 'IDLE'
            r.box = r.dest = ''
        # The heartbeats arrive, and the decision of the pair of the last scenario is forgotten
        # (priority_hold 8 s): the roles of the robots can be the other way round now.
        time.sleep(11.0)
        self.conflicts.clear()
        send = self.fleet_run.send_goal_async(RunMission.Goal(box_ids=['BOX_A']))
        self.assertTrue(self.wait_until(send.done, 10.0))
        handle = send.result()
        self.assertTrue(handle.accepted)
        self.assertTrue(self.wait_until(
            lambda: any(r.state == 'PLACING' for r in self.robots.values()), 120.0),
            'no robot placed the box')
        worker = next(r for r in self.robots.values() if r.state == 'PLACING')
        mover = next(r for r in self.robots.values() if r is not worker)
        mover.x, mover.y = START[mover.id]       # idle, far from home: the coordinator sends it
        res = handle.get_result_async()
        self.assertTrue(self.wait_until(res.done, 150.0), 'fleet mission did not end')
        self.assertTrue(self.wait_until(
            lambda: all(abs(r.x - HOME[r.id][0]) + abs(r.y - HOME[r.id][1]) < 1.0
                        for r in self.robots.values()), 90.0), 'a robot did not get home')
        return worker, mover, res.result().result

    def zone_events(self, mover):
        return [c for c in self.conflicts if c.type == 'ZONE' and c.yielding_robot == mover.id]

    def test_1_a_robot_goes_around_the_zone_of_the_robot_that_works(self):
        worker, mover, result = self.scenario(avoid=True)
        self.assertTrue(result.success, result.message)
        texts = ' | '.join(c.resolution for c in self.zone_events(mover))
        self.assertIn('goes around', texts, f'no reroute: {texts or self.conflicts}')
        self.assertIn('plans a route around', texts)
        self.assertEqual(mover.pause_calls, 0, 'the robot that could go around was paused')

    def test_2_a_robot_waits_if_it_finds_no_route(self):
        worker, mover, result = self.scenario(avoid=False)
        self.assertTrue(result.success, result.message)
        texts = ' | '.join(c.resolution for c in self.zone_events(mover))
        self.assertIn('no route around', texts, f'no fallback: {texts or self.conflicts}')
        # The robot goes home on a navigation goal of the coordinator: the wait cancels the
        # goal and the coordinator sends it again when the zone is free (a robot with a
        # mission is paused).
        zone = self.zone_events(mover)
        self.assertTrue(any(c.status == 'RESOLVED' for c in zone), 'the wait never ended')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
