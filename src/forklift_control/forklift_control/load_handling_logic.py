"""
Pickup and placement logic without ROS. Unit tests: test/test_load_handling_logic.py.

Conventions: planar poses (x, y, yaw) are in one fixed frame (odom during a manoeuvre). The
load frame is the frame of the mission (center of the pallet footprint on the floor, +x = QR
face). A "docking" pose puts the robot base on the +x axis of the load, with the robot
pointed at the load.
"""

from dataclasses import dataclass
import math
import statistics


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def compose(self, other):
        """Return self ∘ other (other is in the frame of self)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(self.x + c * other.x - s * other.y, self.y + s * other.x + c * other.y,
                      wrap(self.yaw + other.yaw))

    def inverse(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(-c * self.x - s * self.y, s * self.x - c * self.y, wrap(-self.yaw))

    def relative(self, other):
        """Return other in the frame of self."""
        return self.inverse().compose(other)


def nominal_load_in_base(dock_standoff):
    """Load pose in the base frame when the forks go in exactly as planned."""
    return Pose2D(dock_standoff, 0.0, math.pi)


def placement_poses(dest_load, load_in_base, pre_back):
    """
    Robot (pre, dock) poses that put a carried load down exactly at dest_load.

    load_in_base is the real position of the load on the forks (measured at the pickup).
    Thus, a change in the insertion depth does not cause a placement error. pre is
    pre_back metres behind dock, along the heading of the robot.
    """
    dock = dest_load.compose(load_in_base.inverse())
    return dock.compose(Pose2D(-pre_back, 0.0, 0.0)), dock


def plausible_load_in_base(load_in_base, dock_standoff, short_tol, long_tol, lateral_tol,
                           yaw_tol):
    """Return True if a measured pose of the load on the forks is physically possible."""
    return (dock_standoff - short_tol <= load_in_base.x <= dock_standoff + long_tol and
            abs(load_in_base.y) <= lateral_tol and
            abs(wrap(load_in_base.yaw - math.pi)) <= yaw_tol)


def load_pose_from_qr(qr_x, qr_y, normal_yaw, qr_offset_x):
    """Load frame from the QR center and the normal of its face (the +x axis of the load)."""
    return Pose2D(qr_x - qr_offset_x * math.cos(normal_yaw),
                  qr_y - qr_offset_x * math.sin(normal_yaw), wrap(normal_yaw))


def docking_pose(load, standoff):
    """Robot base pose at `standoff` metres along the +x axis of the load, pointed at the load."""
    return load.compose(Pose2D(standoff, 0.0, math.pi))


@dataclass(frozen=True)
class LineErrors:
    remaining: float   # remaining distance along the target heading (for reverse motion: rearward)
    lateral: float     # offset of the robot to the left of the target line, m
    heading: float     # robot yaw - target yaw, rad


def line_errors(robot, target, reverse=False):
    rel = target.relative(robot)          # robot in the target frame
    remaining = rel.x if reverse else -rel.x
    return LineErrors(remaining, rel.y, rel.yaw)


@dataclass(frozen=True)
class ApproachGains:
    max_speed: float = 0.12
    min_speed: float = 0.04           # creep speed for the last `creep_distance`
    decel: float = 0.4                # m/s^2, below the limit of the drive controller (0.5)
    creep_distance: float = 0.03      # m
    entry_length: float = 0.0         # m at the start of the segment with the speed `entry_speed`
    entry_speed: float = 0.15
    strafe_gain: float = 2.0          # holonomic robots: lateral speed = gain * lateral error
    max_strafe: float = 0.15          # m/s
    heading_gain: float = 2.0
    lateral_gain: float = 5.0         # necessary heading = -atan(lateral_gain * lateral)
    max_angular: float = 0.4          # (the gains remove 15 cm / 10 deg in 0.7 m)


def approach_command(err, gains, reverse=False, travelled=None):
    """
    (v, w) to get to a target pose along its line.

    The robot moves along the target line. It turns its heading to -atan(k * lateral)
    (for reverse motion: +atan). For a unicycle, this converges on the line. The speed
    follows a braking profile: v = sqrt(min_speed^2 + 2 * decel * (remaining - creep_distance)),
    limited by max_speed. The robot brakes at a constant deceleration and it creeps at min_speed
    for the last centimetres. (The older proportional law, v = 0.8 * remaining, has a time constant
    of 1.25 s: the last 20 cm took seconds and the maximum speed was not reached.) The speed
    is zero when the robot is at the target.

    `travelled` is the distance since the start of the segment. If gains.entry_length is set, the
    speed is limited to gains.entry_speed during the first entry_length metres (the fork tips
    enter the pallet pocket there; a fast contact pushed the pallet by 20 cm).
    """
    if err.remaining <= 0.0:
        return 0.0, 0.0
    limit = gains.max_speed
    if travelled is not None and travelled < gains.entry_length:
        limit = min(limit, gains.entry_speed)
    speed = min(limit, math.sqrt(
        gains.min_speed ** 2 + 2.0 * gains.decel * max(0.0, err.remaining - gains.creep_distance)))
    v = -speed if reverse else speed
    desired = math.atan(gains.lateral_gain * err.lateral) * (1.0 if reverse else -1.0)
    w = gains.heading_gain * wrap(desired - err.heading)
    w = max(-gains.max_angular, min(gains.max_angular, w))
    return v, w


def holonomic_command(err, gains, reverse=False, travelled=None):
    """
    (vx, vy, w) in the robot frame for a robot that can move sideways (Mecanum).

    The robot moves along the target line with the speed profile of approach_command(). It removes
    the lateral error with a sideways speed and the heading error with the angular speed. It does
    not steer the heading to the line: the forks stay parallel to the line (important at the
    pallet). The line velocity (a, b) in the target frame is rotated into the robot frame.
    """
    if err.remaining <= 0.0:
        return 0.0, 0.0, 0.0
    a, _ = approach_command(err, gains, reverse, travelled)
    b = max(-gains.max_strafe, min(gains.max_strafe, -gains.strafe_gain * err.lateral))
    h = err.heading
    vx = a * math.cos(h) + b * math.sin(h)
    vy = -a * math.sin(h) + b * math.cos(h)
    w = max(-gains.max_angular, min(gains.max_angular, -gains.heading_gain * wrap(h)))
    return vx, vy, w


def strafe_command(err, max_speed, gain=2.0, min_speed=0.03):
    """Sideways speed that removes the lateral error of the line in place (holonomic robots)."""
    vy = -gain * err.lateral
    if abs(vy) < min_speed:
        vy = math.copysign(min_speed, vy)
    return max(-max_speed, min(max_speed, vy))


def turn_command(err, max_angular, gain=2.0, min_angular=0.08):
    """Angular speed that turns the robot in place to the heading of the line."""
    w = -gain * err.heading
    if abs(w) < min_angular:
        w = math.copysign(min_angular, w)
    return max(-max_angular, min(max_angular, w))


def face_depth_correction(measured, expected, limit, minimum):
    """
    Return the insertion correction (m, + = deeper) from the LiDAR range to a platform face.

    `measured - expected` is the depth error of the localization: the face is that much farther
    than the map says, so the robot is that much short of where it thinks it is. The result is
    limited to +/- limit; a difference below `minimum` is noise (0.0).
    """
    diff = measured - expected
    if abs(diff) < minimum:
        return 0.0
    return max(-limit, min(limit, diff))


def staging_behind(robot, staging, max_lateral=0.35, max_yaw=math.radians(25.0), max_dist=1.2):
    """
    Return True if the staging pose is a short straight reverse behind the robot.

    After a failed placement the robot stands at the pre-insertion pose, in front of the staging
    pose and the platform (the fork tips near its face). Nav2 cannot reverse (allow_reversing is
    off) and a turn there would swing the forks and the load into the platform, so it gives up
    there. The staging pose is on the approach line, behind the robot: it reverses straight.
    robot, staging: Pose2D in the same frame.
    """
    rel = robot.relative(staging)
    return (-max_dist <= rel.x < -0.15 and abs(rel.y) <= max_lateral
            and abs(math.atan2(math.sin(rel.yaw), math.cos(rel.yaw))) <= max_yaw)


def is_aligned(err, lateral_tol, heading_tol):
    return abs(err.lateral) <= lateral_tol and abs(err.heading) <= heading_tol


class RobustTarget:
    """Median of the latest load-pose estimates (this rejects one bad detection)."""

    def __init__(self, window=10):
        self.window = window
        self.samples = []

    def add(self, pose):
        self.samples.append(pose)
        self.samples = self.samples[-self.window:]

    def __len__(self):
        return len(self.samples)

    def estimate(self):
        if not self.samples:
            return None
        ref = self.samples[-1].yaw
        # unwrap the angle near the latest value
        yaws = [ref + wrap(p.yaw - ref) for p in self.samples]
        return Pose2D(statistics.median(p.x for p in self.samples),
                      statistics.median(p.y for p in self.samples),
                      wrap(statistics.median(yaws)))

    def spread(self):
        """Maximum distance from a sample to the median (consistency check)."""
        est = self.estimate()
        return max(math.hypot(p.x - est.x, p.y - est.y) for p in self.samples) if est else 0.0


@dataclass(frozen=True)
class ForkHeights:
    """Lift joint positions for each phase (joint q = fork top height - fork_min_height)."""

    insert: float
    transport: float
    place_raised: float
    release: float


def fork_heights(load, surface_height, fork_min_height, fork_thickness, insert_fork_top,
                 transport_clearance, place_clearance, release_gap):
    """
    Calculate the lift set-points from the load geometry and the robot geometry.

    insert:       fork top at insert_fork_top (it must go below the deck and above the floor)
    transport:    pallet bottom at transport_clearance above the floor
    place_raised: pallet bottom at place_clearance above the destination surface
    release:      fork top at release_gap below the deck underside when the pallet is on the
                  surface (the fork bottom must stay above that surface)
    """
    pocket = load.pocket_height                  # pallet bottom -> deck underside
    if not fork_thickness < insert_fork_top < pocket:
        raise ValueError('insertion fork top must be between the floor and the deck underside')
    release_top = surface_height + pocket - release_gap
    if release_top - fork_thickness <= surface_height:
        raise ValueError('release height would put the forks into the surface')
    return ForkHeights(
        insert=insert_fork_top - fork_min_height,
        transport=transport_clearance + pocket - fork_min_height,
        place_raised=surface_height + place_clearance + pocket - fork_min_height,
        release=release_top - fork_min_height)


@dataclass
class PickupHeights:
    """Lift joint positions for a pickup (q = fork top height - fork_min_height)."""

    insert: float       # forks go into the pockets, the camera looks at the load
    lift: float         # the load is lifted off the surface (and carried out of the platform)
    transport: float    # the load is carried at this height (after it left the platform)


def pickup_heights(load, surface_height, fork_min_height, fork_thickness, insert_fork_top,
                   transport_clearance, place_clearance, release_gap):
    """
    Return the lift positions for a pickup from the floor or from a deck.

    Floor (surface_height 0): the pallet is lifted to the transport height at once.
    Deck: the forks go in at the deck height, the pallet is lifted 0.05 m off the deck
    (place_clearance), the robot moves out, then the forks go down to the transport height.
    """
    args = (fork_min_height, fork_thickness, insert_fork_top, transport_clearance,
            place_clearance, release_gap)
    floor = fork_heights(load, 0.0, *args)
    if surface_height <= 0.0:
        return PickupHeights(floor.insert, floor.transport, floor.transport)
    raised = fork_heights(load, surface_height, *args)
    return PickupHeights(surface_height + floor.insert, raised.place_raised, floor.transport)


def choose_detection(candidates, expected_box_id=None):
    """
    Return the (detection, lateral) pair of the load that the robot must handle.

    candidates: list of (detection, lateral offset in the base frame) for loads that are
    ahead. The expected box wins (two loads one above the other have the same lateral
    offset, for example on a rack). Without the expected box, the nearest to the
    centre line wins. Return None if there is no candidate.
    """
    if not candidates:
        return None
    mine = [c for c in candidates if expected_box_id and getattr(c[0], 'box_id', '') ==
            expected_box_id and getattr(c[0], 'valid', False)]
    return min(mine or candidates, key=lambda c: abs(c[1]))


def load_supported(estimated_kg, expected_kg, low_fraction, high_fraction):
    return low_fraction * expected_kg <= estimated_kg <= high_fraction * expected_kg
