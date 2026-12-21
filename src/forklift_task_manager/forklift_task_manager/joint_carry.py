"""
Control laws of two forklifts that carry one rigid load (no ROS, tested).

The load is one body. The leader (a differential robot) drives and the follower (a robot that can
move sideways) keeps its place in the frame of the leader:

  * `follower_command`: the follower tracks the pose `leader pose o offset` with the speed that
    the leader gives to that point (the speed of the leader and the turn of the leader around
    its own centre) and a correction of the error;
  * `turn_command`: the leader turns the load about the centre of the load. The leader is
    `s` m beside the centre (to the side, `s` along its y axis), so it drives on a circle of
    radius |s| with v = -w * s (the circle is tangent to its heading: a differential robot
    can do it);
  * `slow_factor`: the leader slows down when the follower is behind.
"""

from dataclasses import dataclass
import math


def wrap(angle):
    """Return the angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class FollowGains:
    kp: float = 1.5               # 1/s, position error to speed
    kyaw: float = 2.0             # 1/s, yaw error to turn rate
    max_speed: float = 0.6        # m/s
    max_turn: float = 0.6         # rad/s


def compose(pose, other):
    """Return pose o other (other is in the frame of pose); a pose is (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * other[0] - s * other[1], pose[1] + s * other[0] + c * other[1],
            wrap(pose[2] + other[2]))


def relative(pose, other):
    """Return `other` in the frame of `pose` (the inverse of `compose`)."""
    dx, dy = other[0] - pose[0], other[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(other[2] - pose[2]))


def follower_command(leader, leader_twist, offset, mine, gains=FollowGains()):
    """
    Return (vx, vy, wz) in the frame of the follower.

    leader: pose (x, y, yaw) in the map frame; leader_twist: (vx, vy, w) in the leader frame;
    offset: pose of the follower in the leader frame; mine: pose of the follower (map frame).
    """
    target = compose(leader, offset)
    c, s = math.cos(leader[2]), math.sin(leader[2])
    rx, ry = target[0] - leader[0], target[1] - leader[1]
    # the speed of the point of the load where the follower is: the leader's speed plus the turn
    # of the leader about its own centre
    vx = c * leader_twist[0] - s * leader_twist[1] - leader_twist[2] * ry
    vy = s * leader_twist[0] + c * leader_twist[1] + leader_twist[2] * rx
    vx += gains.kp * (target[0] - mine[0])
    vy += gains.kp * (target[1] - mine[1])
    speed = math.hypot(vx, vy)
    if speed > gains.max_speed:
        vx, vy = vx * gains.max_speed / speed, vy * gains.max_speed / speed
    wz = leader_twist[2] + gains.kyaw * wrap(target[2] - mine[2])
    wz = max(-gains.max_turn, min(gains.max_turn, wz))
    cm, sm = math.cos(mine[2]), math.sin(mine[2])
    return cm * vx + sm * vy, -sm * vx + cm * vy, wz


def tracking_error(leader, offset, mine):
    """Return the distance (m) of the follower from its place in the frame of the leader."""
    target = compose(leader, offset)
    return math.hypot(target[0] - mine[0], target[1] - mine[1])


def turn_command(yaw_error, side, max_turn=0.25, gain=1.0, min_turn=0.12, tolerance=0.03,
                 scale=1.0):
    """
    Return (v, w) of the leader that turns the load about its centre; (0, 0) when done.

    yaw_error: target yaw minus yaw (rad); side: the y of the leader in the frame of the centre
    (m, negative if the leader is on the right of the centre); scale: 0..1, slows the turn.
    The speed |v| stays above 0.05 m/s: below that, the rear safety filter takes the command for a
    turn on the spot and blocks it because the partner stands in the swing radius of the rear.
    """
    if abs(yaw_error) < tolerance:
        return 0.0, 0.0
    w = math.copysign(min(max_turn, max(min_turn, gain * abs(yaw_error))), yaw_error) * scale
    return -w * side, w


def slow_factor(error, soft=0.15, hard=0.40):
    """Return 1 for a small error of the follower, 0 for a large one (linear between)."""
    if error <= soft:
        return 1.0
    if error >= hard:
        return 0.0
    return (hard - error) / (hard - soft)
