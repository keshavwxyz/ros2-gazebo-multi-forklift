"""Unit tests for the pickup and placement logic (geometry, controller, heights, checks)."""

import math
import pathlib

from forklift_control.load_handling_logic import (approach_command, ApproachGains,
                                                  docking_pose, face_depth_correction,
                                                  fork_heights, is_aligned,
                                                  line_errors, load_pose_from_qr,
                                                  load_supported, nominal_load_in_base,
                                                  placement_poses, plausible_load_in_base,
                                                  Pose2D, RobustTarget, staging_behind)
import pytest


def mission():
    from forklift_task_manager.mission_config import load_mission
    path = (pathlib.Path(__file__).resolve().parents[2] / 'forklift_task_manager' / 'config' /
            'warehouse_mission.yaml')
    return load_mission(path)


def test_pose_algebra():
    a = Pose2D(1.0, 2.0, math.pi / 2)
    b = Pose2D(0.5, 0.0, 0.0)
    c = a.compose(b)
    assert (c.x, c.y, c.yaw) == pytest.approx((1.0, 2.5, math.pi / 2))
    back = a.relative(c)
    assert (back.x, back.y, back.yaw) == pytest.approx((0.5, 0.0, 0.0), abs=1e-12)
    ident = a.compose(a.inverse())
    assert (ident.x, ident.y, ident.yaw) == pytest.approx((0, 0, 0), abs=1e-12)


def test_load_pose_from_qr_and_docking():
    # the QR code is 0.30 m in front of the load center, and its face points to +y
    load = load_pose_from_qr(1.0, -4.3, math.pi / 2, 0.30)
    assert (load.x, load.y, load.yaw) == pytest.approx((1.0, -4.6, math.pi / 2))
    dock = docking_pose(load, 0.80)
    assert (dock.x, dock.y) == pytest.approx((1.0, -3.8))
    assert dock.yaw == pytest.approx(-math.pi / 2)


def test_line_error_signs():
    target = Pose2D(0.0, 0.0, 0.0)            # approach along +x and stop at the origin
    e = line_errors(Pose2D(-1.0, 0.2, 0.1), target)
    assert e.remaining == pytest.approx(1.0)
    assert e.lateral == pytest.approx(0.2)    # the robot is to the left of the line
    assert e.heading == pytest.approx(0.1)
    e_rev = line_errors(Pose2D(1.0, 0.0, 0.0), target, reverse=True)
    assert e_rev.remaining == pytest.approx(1.0)


def simulate(start, target, reverse=False, steps=1500, dt=0.05, gains=ApproachGains()):
    x, y, yaw = start.x, start.y, start.yaw
    for _ in range(steps):
        err = line_errors(Pose2D(x, y, yaw), target, reverse)
        v, w = approach_command(err, gains, reverse)
        if v == 0.0:
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
    return line_errors(Pose2D(x, y, yaw), target, reverse)


@pytest.mark.parametrize('lateral,heading_deg', [(0.0, 0.0), (0.12, 0.0), (-0.12, 6.0),
                                                 (0.08, -8.0), (0.15, 10.0)])
def test_forward_approach_converges_on_the_line(lateral, heading_deg):
    """With the staging-level errors, the controller is in the insertion tolerance after 0.7 m."""
    target = Pose2D(0.0, 0.0, 0.0)
    final = simulate(Pose2D(-0.7, lateral, math.radians(heading_deg)), target)
    assert abs(final.remaining) < 0.02
    assert is_aligned(final, 0.03, math.radians(2.0)), final


def test_reverse_follows_the_line_back():
    target = Pose2D(-1.0, 0.0, 0.0)            # move rearward 1 m along the same heading
    final = simulate(Pose2D(0.0, 0.02, math.radians(1.0)), target, reverse=True)
    assert abs(final.remaining) < 0.02
    assert abs(final.lateral) < 0.03


def test_command_limits():
    g = ApproachGains()
    v, w = approach_command(line_errors(Pose2D(-5, 2.0, 1.0), Pose2D(0, 0, 0)), g)
    assert 0 < v <= g.max_speed and abs(w) <= g.max_angular
    assert approach_command(line_errors(Pose2D(0.1, 0, 0), Pose2D(0, 0, 0)), g) == (0.0, 0.0)


def test_robust_target_rejects_an_outlier():
    t = RobustTarget(window=5)
    for x in (1.00, 1.01, 0.99, 1.00):
        t.add(Pose2D(x, 0.0, 0.0))
    t.add(Pose2D(3.0, 1.0, 1.0))                # one bad detection
    est = t.estimate()
    assert est.x == pytest.approx(1.0, abs=0.011) and est.y == pytest.approx(0.0)
    assert t.spread() > 1.0


def test_robust_target_yaw_across_pi():
    t = RobustTarget()
    for yaw in (math.pi - 0.01, -math.pi + 0.01, math.pi - 0.02):
        t.add(Pose2D(0, 0, yaw))
    assert abs(abs(t.estimate().yaw) - math.pi) < 0.02


def test_fork_heights_for_the_mission_load():
    m = mission()
    h = fork_heights(m.load, surface_height=0.25, fork_min_height=0.05, fork_thickness=0.04,
                     insert_fork_top=0.07, transport_clearance=0.18, place_clearance=0.05,
                     release_gap=0.05)
    assert h.insert == pytest.approx(0.02)            # fork top 0.07, the pocket is from 0 to 0.12
    assert h.transport == pytest.approx(0.25)         # pallet bottom 0.18 > LiDAR plane 0.12
    assert h.place_raised == pytest.approx(0.37)      # pallet bottom 0.30 above a 0.25 deck
    assert h.release == pytest.approx(0.27)           # fork top 0.32: 5 cm below the deck,
    #                                                   fork bottom 0.28 above the platform


def test_fork_heights_reject_impossible_geometry():
    m = mission()
    with pytest.raises(ValueError):
        fork_heights(m.load, 0.25, 0.05, 0.04, insert_fork_top=0.13,
                     transport_clearance=0.18, place_clearance=0.05, release_gap=0.05)
    with pytest.raises(ValueError):
        fork_heights(m.load, 0.25, 0.05, 0.04, 0.07, 0.18, 0.05, release_gap=0.10)


def test_load_supported_window():
    assert load_supported(29.0, 30.0, 0.5, 2.0)
    assert not load_supported(3.0, 30.0, 0.5, 2.0)    # the forks are not below the deck
    assert not load_supported(90.0, 30.0, 0.5, 2.0)   # the forks are caught on an object


def test_nominal_placement_matches_docking_poses():
    dest = Pose2D(-3.0, 5.3, -math.pi / 2)
    pre, dock = placement_poses(dest, nominal_load_in_base(0.8), 0.5)
    for got, want in ((dock, docking_pose(dest, 0.8)), (pre, docking_pose(dest, 1.3))):
        assert (got.x, got.y) == pytest.approx((want.x, want.y), abs=1e-9)
        assert math.cos(got.yaw - want.yaw) == pytest.approx(1.0)


@pytest.mark.parametrize('depth,lateral,yaw_deg', [(0.864, 0.0, 0.0), (0.80, 0.02, 0.0),
                                                   (0.83, -0.01, 2.0)])
def test_placement_compensates_where_the_load_sits(depth, lateral, yaw_deg):
    dest = Pose2D(3.0, 5.3, -math.pi / 2)
    carried = Pose2D(depth, lateral, math.pi + math.radians(yaw_deg))
    _, dock = placement_poses(dest, carried, 0.5)
    placed = dock.compose(carried)                 # the final position of the load
    assert (placed.x, placed.y) == pytest.approx((dest.x, dest.y), abs=1e-9)
    assert math.cos(placed.yaw - dest.yaw) == pytest.approx(1.0)


def test_plausibility_rejects_impossible_load_poses():
    nominal = nominal_load_in_base(0.8)
    assert plausible_load_in_base(nominal, 0.8, 0.05, 0.2, 0.04, 0.09)
    assert plausible_load_in_base(Pose2D(0.95, 0.03, math.pi), 0.8, 0.05, 0.2, 0.04, 0.09)
    assert not plausible_load_in_base(Pose2D(0.70, 0.0, math.pi), 0.8, 0.05, 0.2, 0.04, 0.09)
    assert not plausible_load_in_base(Pose2D(0.8, 0.06, math.pi), 0.8, 0.05, 0.2, 0.04, 0.09)
    assert not plausible_load_in_base(Pose2D(0.8, 0.0, 0.0), 0.8, 0.05, 0.2, 0.04, 0.09)


def test_speed_reaches_the_maximum_on_a_docking_segment():
    """The old law (0.8 x remaining) never reached 0.25 m/s on 0.7 m; the braking profile does."""
    g = ApproachGains(max_speed=0.25)
    v, _ = approach_command(line_errors(Pose2D(-0.7, 0, 0), Pose2D(0, 0, 0)), g)
    assert v == pytest.approx(0.25)


def test_speed_decreases_monotonically_to_the_creep_speed():
    g = ApproachGains(max_speed=0.5)
    speeds = [approach_command(line_errors(Pose2D(-r / 100, 0, 0), Pose2D(0, 0, 0)), g)[0]
              for r in range(100, 0, -1)]
    assert all(a >= b for a, b in zip(speeds, speeds[1:]))
    assert speeds[-1] == pytest.approx(g.min_speed)


def test_braking_never_needs_more_than_the_configured_deceleration():
    g = ApproachGains(max_speed=0.8, decel=0.4)
    for r in (0.05, 0.1, 0.3, 0.6, 1.0):
        v, _ = approach_command(line_errors(Pose2D(-r, 0, 0), Pose2D(0, 0, 0)), g)
        # braking distance from v to the creep speed fits into the remaining distance
        assert (v ** 2 - g.min_speed ** 2) / (2 * g.decel) <= r - g.creep_distance + 1e-9


def test_a_docking_segment_is_fast():
    """0.7 m at 0.25 m/s with the braking profile takes about 4 s (the old law took 15 s)."""
    g = ApproachGains(max_speed=0.25)
    x, t, dt = -0.7, 0.0, 0.05
    while True:
        v, _ = approach_command(line_errors(Pose2D(x, 0, 0), Pose2D(0, 0, 0)), g)
        if line_errors(Pose2D(x, 0, 0), Pose2D(0, 0, 0)).remaining <= 0.005:
            break
        x += v * dt
        t += dt
        assert t < 20
    assert t < 5.0, t


def test_turn_command_turns_towards_the_line_and_is_limited():
    from forklift_control.load_handling_logic import LineErrors, turn_command
    assert turn_command(LineErrors(0.5, 0.0, math.radians(3)), 0.4) < 0      # robot yawed left
    assert turn_command(LineErrors(0.5, 0.0, math.radians(-3)), 0.4) > 0
    assert abs(turn_command(LineErrors(0.5, 0.0, math.radians(90)), 0.4)) == pytest.approx(0.4)
    assert abs(turn_command(LineErrors(0.5, 0.0, math.radians(0.1)), 0.4)) >= 0.08  # no stall


def test_entry_zone_limits_the_speed_at_the_start_of_the_insertion():
    g = ApproachGains(max_speed=0.25, entry_length=0.3, entry_speed=0.15)
    err = line_errors(Pose2D(-0.7, 0, 0), Pose2D(0, 0, 0))
    assert approach_command(err, g, travelled=0.1)[0] == pytest.approx(0.15)
    assert approach_command(err, g, travelled=0.31)[0] == pytest.approx(0.25)
    assert approach_command(err, g)[0] == pytest.approx(0.25)       # no information: no limit


def test_holonomic_command_strafes_instead_of_steering():
    from forklift_control.load_handling_logic import holonomic_command
    g = ApproachGains(max_speed=0.3, max_strafe=0.15)
    # The robot is 5 cm to the left of the line and parallel to it: it moves forward and right.
    vx, vy, w = holonomic_command(line_errors(Pose2D(-0.7, 0.05, 0), Pose2D(0, 0, 0)), g)
    assert vx > 0 and vy < 0 and w == 0.0
    assert abs(vy) <= g.max_strafe
    # Reverse: the same lateral correction, rearward speed.
    vx, vy, _ = holonomic_command(
        line_errors(Pose2D(0.0, 0.05, 0), Pose2D(-1.0, 0, 0), reverse=True), g, reverse=True)
    assert vx < 0 and vy < 0
    # The heading is corrected with the angular speed (the robot yawed left: it turns right).
    _, _, w = holonomic_command(line_errors(Pose2D(-0.7, 0, 0.1), Pose2D(0, 0, 0)), g)
    assert w < 0
    assert holonomic_command(line_errors(Pose2D(0.1, 0, 0), Pose2D(0, 0, 0)), g) == (0, 0, 0)


@pytest.mark.parametrize('lateral,heading_deg', [(0.12, 0.0), (-0.12, 6.0), (0.15, -10.0)])
def test_holonomic_approach_converges_on_the_line(lateral, heading_deg):
    from forklift_control.load_handling_logic import holonomic_command
    g = ApproachGains(max_speed=0.3, max_strafe=0.15, max_angular=0.8)
    x, y, yaw, dt = -0.7, lateral, math.radians(heading_deg), 0.05
    for _ in range(1500):
        err = line_errors(Pose2D(x, y, yaw), Pose2D(0, 0, 0))
        vx, vy, w = holonomic_command(err, g)
        if vx == 0.0 and vy == 0.0:
            break
        x += (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt
        y += (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt
        yaw += w * dt
    final = line_errors(Pose2D(x, y, yaw), Pose2D(0, 0, 0))
    assert abs(final.remaining) < 0.02
    assert is_aligned(final, 0.03, math.radians(2.0)), final


def test_strafe_command_direction_and_limits():
    from forklift_control.load_handling_logic import LineErrors, strafe_command
    assert strafe_command(LineErrors(0.5, 0.04, 0.0), 0.1) < 0       # the robot is on the left
    assert strafe_command(LineErrors(0.5, -0.04, 0.0), 0.1) > 0
    assert abs(strafe_command(LineErrors(0.5, 0.5, 0.0), 0.1)) == pytest.approx(0.1)
    assert abs(strafe_command(LineErrors(0.5, 0.001, 0.0), 0.1)) >= 0.03


def test_insertion_does_not_steer_to_the_line_with_zero_lateral_gain():
    """A small lateral error must not turn the robot (the fork tips are 1.38 m ahead)."""
    g = ApproachGains(max_speed=0.25, lateral_gain=0.0)
    _, w = approach_command(line_errors(Pose2D(-0.7, 0.02, 0.0), Pose2D(0, 0, 0)), g)
    assert w == 0.0
    # The heading error is still corrected.
    _, w = approach_command(line_errors(Pose2D(-0.7, 0.02, 0.05), Pose2D(0, 0, 0)), g)
    assert w < 0
    # With the old gain the same lateral error gave a turn of about 5 degrees.
    _, w_old = approach_command(line_errors(Pose2D(-0.7, 0.018, 0.0), Pose2D(0, 0, 0)),
                                ApproachGains(max_speed=0.25))
    assert abs(w_old) > 0.1


def test_tip_swing_of_the_old_steering_law_exceeds_the_pocket_clearance():
    """Heading the robot to atan(5 * lateral) moves the tips by more than the 0.10 m clearance."""
    tip_offset = 1.38
    swing = tip_offset * math.tan(math.atan(5.0 * 0.018))
    assert swing > 0.10 - 0.03          # nearly all of the clearance (alignment error 3 cm)


# ------------------------------------------------------- choose_detection (two loads on a rack)

class _Det:
    def __init__(self, box_id, valid=True):
        self.box_id, self.valid = box_id, valid


def test_choose_detection_prefers_the_expected_box_over_the_nearest_one():
    from forklift_control.load_handling_logic import choose_detection
    upper, lower = _Det('BOX_D'), _Det('BOX_F')
    # the lower pallet is 1 cm nearer to the centre line, but the robot works on BOX_D
    assert choose_detection([(lower, 0.00), (upper, 0.01)], 'BOX_D')[0] is upper
    # without the expected box in the list, the nearest wins (the identity check then fails)
    assert choose_detection([(lower, 0.30), (_Det('BOX_X'), 0.05)], 'BOX_D')[0].box_id == 'BOX_X'
    assert choose_detection([(lower, 0.30), (upper, 0.05)])[0] is upper
    assert choose_detection([], 'BOX_D') is None


def test_choose_detection_ignores_an_invalid_code_of_the_expected_box():
    from forklift_control.load_handling_logic import choose_detection
    bad, other = _Det('BOX_D', valid=False), _Det('BOX_F')
    assert choose_detection([(bad, 0.0), (other, 0.1)], 'BOX_D')[0] is bad   # nearest, not a match


# ----------------------------------------------------------------- pickup from a deck

HANDLER = {'fork_min_height': 0.05, 'fork_thickness': 0.04, 'insert_fork_top': 0.07,
           'transport_clearance': 0.18, 'place_clearance': 0.05, 'release_gap': 0.05}


def _load():
    from forklift_task_manager.mission_config import default_mission_path, load_mission
    return load_mission(default_mission_path()).load


def test_the_floor_pickup_heights_are_unchanged():
    from forklift_control.load_handling_logic import fork_heights, pickup_heights
    old = fork_heights(_load(), 0.25, **HANDLER)
    new = pickup_heights(_load(), 0.0, **HANDLER)
    assert new.insert == pytest.approx(old.insert)
    assert new.lift == pytest.approx(old.transport) == pytest.approx(new.transport)


@pytest.mark.parametrize('deck', [0.30, 1.30])
def test_a_deck_pickup_goes_in_at_the_deck_height_and_lifts_the_pallet_off_it(deck):
    from forklift_control.load_handling_logic import pickup_heights
    floor = pickup_heights(_load(), 0.0, **HANDLER)
    h = pickup_heights(_load(), deck, **HANDLER)
    pocket = _load().pocket_height
    assert h.insert == pytest.approx(deck + floor.insert)               # same pocket clearance
    # fork top = q + 0.05: the pallet bottom is place_clearance above the deck
    assert h.lift + HANDLER['fork_min_height'] - pocket == pytest.approx(deck + 0.05)
    assert h.lift == pytest.approx(deck + 0.12)                    # the lift_margin of fleet.yaml
    assert h.transport == pytest.approx(floor.transport) and h.transport < h.lift


def test_staging_behind_is_a_short_straight_reverse_on_the_approach_line():
    staging = Pose2D(6.6, -3.9, -math.pi / 2)             # facing the platform to the south
    # at the pre-insertion pose: 0.65 m in front of the staging pose, 9 deg and 16 cm off
    robot = Pose2D(6.76, -4.55, math.radians(-81.0))
    assert staging_behind(robot, staging)
    assert not staging_behind(Pose2D(6.6, -3.2, -math.pi / 2), staging)    # it is in front
    assert not staging_behind(Pose2D(6.6, -5.3, -math.pi / 2), staging)    # too far to reverse
    assert not staging_behind(Pose2D(7.6, -4.55, -math.pi / 2), staging)   # 1 m to the side
    assert not staging_behind(Pose2D(6.6, -4.55, math.pi / 2), staging)    # it faces away
    assert not staging_behind(Pose2D(6.6, -3.9, -math.pi / 2), staging)    # it is there


def test_face_depth_correction_follows_the_measured_face_within_limits():
    # the face is 6 cm farther than the map says: insert 6 cm deeper
    assert face_depth_correction(1.16, 1.10, 0.10, 0.01) == pytest.approx(0.06)
    # the face is closer than the map says: insert less
    assert face_depth_correction(1.05, 1.10, 0.10, 0.01) == pytest.approx(-0.05)
    # below the minimum it is noise
    assert face_depth_correction(1.104, 1.10, 0.10, 0.01) == 0.0
    # limited
    assert face_depth_correction(1.30, 1.10, 0.10, 0.01) == pytest.approx(0.10)
    assert face_depth_correction(0.90, 1.10, 0.10, 0.01) == pytest.approx(-0.10)
