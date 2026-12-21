"""
Allocation of the two legs of a handover (docs/handover_mission_plan.md, step 4).

The allocator needs no rule for handovers: a leg is a task like any other, and the
capabilities decide. Leg 1 starts on the upper deck of a rack (1.30 m), which only the
high-lift robot reaches, so no plan can give it to the Mecanum robot. Leg 2 starts on the
floor of the transfer station, so both robots can do it and the cost (time) decides; while
the high-lift robot works at the rack, the fast robot is the one that is free.

The numbers come from the files that the simulation uses: fleet.yaml (capabilities) and
warehouse_mission_big_handover.yaml (places).
"""

import pathlib

from forklift_fleet.allocator import AllocatorConfig, can_carry, plan, RobotView, TaskView
from forklift_task_manager.mission_config import load_mission
import pytest
import yaml

PKG = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PKG.parent / 'forklift_task_manager' / 'config'
FLEET = yaml.safe_load((PKG / 'config' / 'fleet.yaml').read_text())['fleet_coordinator'][
    'ros__parameters']
MISSION = load_mission(CONFIG / 'warehouse_mission_big_handover.yaml')
SOLO = load_mission(CONFIG / 'warehouse_mission_big_handover_solo.yaml')
MARGIN = FLEET['lift_margin']
CFG = AllocatorConfig()


def caps(robot):
    return {'speed': FLEET[f'speed.{robot}'], 'handling_time': FLEET[f'handling_time.{robot}'],
            'max_load_kg': FLEET[f'max_load_kg.{robot}'],
            'max_lift': FLEET[f'max_lift_height.{robot}']}


def robots(at_home=True):
    return [RobotView(r, *FLEET[f'home.{r}'][:2], **caps(r)) for r in FLEET['robots']]


def place_xy(mission, place_id):
    pose = (mission.pickups[place_id] if place_id in mission.pickups
            else mission.destinations[place_id].pose)
    s = mission.staging_pose(pose)
    return (s.x, s.y)


def view(mission, box_id, index):
    leg = mission.leg(box_id, index)
    height = max(mission.pickup_surface_height(leg.pickup_id),
                 mission.destinations[leg.destination_id].surface_height) + MARGIN
    return TaskView(f'task_{box_id}_L{leg.index}', place_xy(mission, leg.pickup_id),
                    place_xy(mission, leg.destination_id), mass_kg=mission.load.mass,
                    lift_height=height)


def test_only_the_high_lift_robot_can_do_the_first_leg():
    high, fast = robots()
    for box in MISSION.box_ids:
        first = view(MISSION, box, 1)
        assert first.lift_height == pytest.approx(1.30 + MARGIN)
        assert can_carry(high, first) and not can_carry(fast, first)


def test_both_robots_can_do_the_second_leg():
    high, fast = robots()
    for box in MISSION.box_ids:
        second = view(MISSION, box, 2)
        assert second.lift_height == pytest.approx(0.25 + MARGIN)
        assert can_carry(high, second) and can_carry(fast, second)


def test_the_first_legs_go_to_the_high_lift_robot_and_the_rest_to_the_fast_one():
    """The plan of the first dispatch: three first legs (the second legs still wait)."""
    assignment, _, _ = plan(robots(), [view(MISSION, b, 1) for b in MISSION.box_ids], cfg=CFG)
    assert [t.task_id for t in assignment['forklift_2']] == []
    assert len(assignment['forklift_1']) == 3
    # the pallet of the first leg stands at the station: now both legs are open
    open_now = [view(MISSION, 'BOX_S', 1), view(MISSION, 'BOX_X', 1),
                view(MISSION, 'BOX_R', 2)]
    assignment, _, _ = plan(robots(), open_now, cfg=CFG)
    assert [t.task_id for t in assignment['forklift_2']] == ['task_BOX_R_L2']


def test_the_fast_robot_drives_the_long_way_and_the_high_lift_robot_the_short_one():
    """The point of the handover: the slow robot stays at the rack, the fast one goes far."""
    def length(task):
        return abs(task.pickup[0] - task.drop[0]) + abs(task.pickup[1] - task.drop[1])
    for box in MISSION.box_ids:
        assert length(view(MISSION, box, 1)) < 0.5 * length(view(MISSION, box, 2))


def test_the_handover_is_planned_faster_than_the_solo_baseline():
    """
    The same three pallets with and without a station, from the home poses.

    This is the estimate of the planner (straight routes, the speeds of fleet.yaml), not a
    measurement in Gazebo: docs/handover_mission_plan.md section 6 asks for runs.
    """
    solo = [view(SOLO, b, 0) for b in SOLO.box_ids]
    _, solo_makespan, _ = plan(robots(), solo, cfg=CFG)
    legs = [view(MISSION, b, i) for b in MISSION.box_ids for i in (1, 2)]
    _, handover_makespan, _ = plan(robots(), legs, cfg=CFG)
    assert handover_makespan < solo_makespan


def test_the_whole_handover_runs_leg_by_leg():
    """
    Play the mission with the real registry and allocator (no ROS, no simulator).

    This is the sequence that the coordinator follows: plan the tasks that are open, give the
    first one of each idle robot to it, and report DELIVERED when it has finished. It shows
    that the two legs fit together: the second leg of a box appears only after its first one
    is done, each box is delivered once, and the rack work stays with the high-lift robot.
    """
    from forklift_fleet.registry import DELIVERED, TaskRegistry
    registry = TaskRegistry([(b.box_id, leg.pickup_id, leg.destination_id, leg.index, leg.count)
                             for b in MISSION.boxes for leg in MISSION.legs(b.box_id)])
    views = {r.robot_id: r for r in robots()}
    done, busy = [], {}
    for _ in range(20):                       # the mission needs 6 legs; the loop must end
        open_tasks = [t for t in registry.unassigned() if t.task_id not in busy.values()]
        idle = [v for v in views.values() if v.robot_id not in busy]
        if idle and open_tasks:
            assignment, _, _ = plan(idle, [TaskView(
                t.task_id, place_xy(MISSION, t.pickup_id), place_xy(MISSION, t.destination_id),
                t.reserved_for, mass_kg=MISSION.load.mass,
                lift_height=max(MISSION.pickup_surface_height(t.pickup_id),
                                MISSION.destinations[t.destination_id].surface_height) + MARGIN)
                for t in open_tasks], cfg=CFG)
            for rid, seq in assignment.items():
                if seq and rid not in busy:
                    granted, task, why = registry.claim(registry.tasks[seq[0].task_id].box_id,
                                                        rid)
                    assert granted, why
                    busy[rid] = task.task_id
        if not busy:
            break
        rid, task_id = sorted(busy.items())[0]          # one robot finishes its leg
        registry.advance(task_id, DELIVERED, rid, 'simulated')
        done.append((rid, task_id))
        del busy[rid]
    assert registry.all_delivered()
    assert registry.delivered_boxes() == ['BOX_R', 'BOX_S', 'BOX_X']
    first_legs = [rid for rid, tid in done if tid.endswith('_L1')]
    assert set(first_legs) == {'forklift_1'}, 'only the high-lift robot may work at the rack'
    assert any(rid == 'forklift_2' for rid, tid in done if tid.endswith('_L2'))
    for box in MISSION.box_ids:
        order = [tid for _, tid in done if tid.startswith(f'task_{box}')]
        assert order == [f'task_{box}_L1', f'task_{box}_L2']
