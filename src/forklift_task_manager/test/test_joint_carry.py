"""Tests of the control laws of two forklifts that carry one load (no ROS)."""

import math

from forklift_task_manager.joint_carry import (compose, follower_command, FollowGains, relative,
                                               slow_factor, tracking_error, turn_command, wrap)
import pytest


def step(pose, v, vy, w, dt):
    """Move a robot pose (x, y, yaw) with body speeds."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + (c * v - s * vy) * dt, pose[1] + (s * v + c * vy) * dt,
            wrap(pose[2] + w * dt))


def test_compose_and_relative_are_inverse():
    a, b = (1.0, -2.0, 0.7), (0.3, 1.2, -0.4)
    assert relative(a, compose(a, b)) == pytest.approx(b)


def test_the_follower_stays_still_in_place():
    leader, offset = (0.0, 0.0, 0.0), (0.0, 1.2, 0.0)
    cmd = follower_command(leader, (0.0, 0.0, 0.0), offset, compose(leader, offset))
    assert cmd == pytest.approx((0.0, 0.0, 0.0))


def test_the_follower_goes_with_the_leader_without_error():
    leader, offset = (0.0, 0.0, math.pi / 2), (0.0, 1.2, 0.0)
    vx, vy, wz = follower_command(leader, (0.4, 0.0, 0.0), offset, compose(leader, offset))
    assert (vx, vy, wz) == pytest.approx((0.4, 0.0, 0.0))     # the same yaw, forward


def test_the_follower_corrects_an_error():
    leader, offset = (0.0, 0.0, 0.0), (0.0, 1.2, 0.0)
    behind = (-0.3, 1.2, 0.0)                    # 0.3 m behind its place
    vx, vy, _ = follower_command(leader, (0.0, 0.0, 0.0), offset, behind)
    assert vx > 0 and abs(vy) < 1e-9
    assert tracking_error(leader, offset, behind) == pytest.approx(0.3)


def test_the_speed_is_limited():
    gains = FollowGains(max_speed=0.5)
    vx, vy, _ = follower_command((0, 0, 0), (0, 0, 0), (0, 1.2, 0), (-5.0, -5.0, 0), gains)
    assert math.hypot(vx, vy) == pytest.approx(0.5)


@pytest.mark.parametrize('side', [-0.6, 0.6])
def test_turning_the_load_about_its_centre_keeps_the_follower_in_place(side):
    """The leader drives the circle, the follower tracks it: the error stays small."""
    dt = 0.05
    centre_offset = (0.0, -side, 0.0)             # the centre in the frame of the leader
    leader = (0.0, 0.0, -math.pi / 2)
    offset = (0.0, 2 * -side, 0.0)                # the follower is on the other side of the centre
    follower = compose(leader, offset)
    centre = compose(leader, centre_offset)
    target = leader[2] + math.pi
    worst = 0.0
    for _ in range(int(40 / dt)):
        v, w = turn_command(wrap(target - leader[2]), side)
        if v == 0.0 and w == 0.0:
            break
        leader = step(leader, v, 0.0, w, dt)
        vx, vy, wz = follower_command(leader, (v, 0.0, w), offset, follower)
        follower = step(follower, vx, vy, wz, dt)
        worst = max(worst, tracking_error(leader, offset, follower))
    assert abs(wrap(leader[2] - target)) < 0.05
    # the leader stayed on the circle about the centre (the radius is |side|)
    assert math.dist(leader[:2], centre[:2]) == pytest.approx(abs(side), abs=0.03)
    assert worst < 0.05


def test_turn_command_has_the_right_signs():
    v, w = turn_command(1.0, side=-0.6)          # the leader on the right turns left: forward
    assert w > 0 and v > 0
    v, w = turn_command(-1.0, side=-0.6)
    assert w < 0 and v < 0
    assert turn_command(0.01, -0.6) == (0.0, 0.0)
    assert turn_command(1.0, -0.6, scale=0.0) == (0.0, 0.0) or turn_command(
        1.0, -0.6, scale=0.0)[1] == 0.0


def test_slow_factor():
    assert slow_factor(0.05) == 1.0
    assert slow_factor(0.5) == 0.0
    assert 0.0 < slow_factor(0.25) < 1.0
