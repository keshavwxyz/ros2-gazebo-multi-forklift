"""A heavy box goes only to a robot that is rated for it."""

import copy
import pathlib

from forklift_fleet.allocator import can_carry, RobotView, TaskView
from forklift_task_manager.mission_config import parse_mission
import yaml

MISSION_FILE = (pathlib.Path(__file__).resolve().parents[2] / 'forklift_task_manager' / 'config'
                / 'warehouse_mission.yaml')


def heavy_task(mass_kg):
    data = copy.deepcopy(yaml.safe_load(MISSION_FILE.read_text()))
    data['boxes'][0]['mass'] = mass_kg
    cfg = parse_mission(data)
    box = cfg.boxes[0].box_id
    return TaskView(f'task_{box}', (0.0, 0.0), (1.0, 0.0), mass_kg=cfg.box_mass(box))


HIGH_LIFT = RobotView('forklift_1', 0.0, 0.0, max_load_kg=500.0)
MECANUM = RobotView('forklift_2', 0.0, 0.0, max_load_kg=150.0)


def test_heavy_box_only_for_the_high_lift_robot():
    task = heavy_task(200.0)
    assert can_carry(HIGH_LIFT, task)
    assert not can_carry(MECANUM, task)


def test_light_box_for_both_robots():
    task = heavy_task(100.0)
    assert can_carry(HIGH_LIFT, task) and can_carry(MECANUM, task)
