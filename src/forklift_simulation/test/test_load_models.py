"""
The QR load models in the repository must agree with the generator output for the mission.

This test finds an old texture (a box with a printed QR code that does not agree with its
configured destination). It also finds texture names that are the same in the renderer
cache of Gazebo.
"""

import filecmp
import importlib.util
import pathlib
import xml.etree.ElementTree as ET

import cv2
from forklift_task_manager.mission_config import load_mission
import numpy as np
import pytest

PKG = pathlib.Path(__file__).resolve().parents[1]
MODELS = PKG / 'models'

spec = importlib.util.spec_from_file_location('gen', PKG / 'scripts' / 'generate_load_models.py')
gen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gen)
MISSION = load_mission(gen.DEFAULT_MISSION)
MISSIONS = [load_mission(p) for p in gen.ALL_MISSIONS]


@pytest.fixture(scope='module')
def regenerated(tmp_path_factory):
    out = tmp_path_factory.mktemp('models')
    return out, gen.generate(out_dir=out)


def test_committed_models_are_up_to_date(regenerated):
    out, written = regenerated
    for name in written:
        for rel in ('model.sdf', 'model.config'):
            assert filecmp.cmp(out / name / rel, MODELS / name / rel, shallow=False), \
                f'{name}/{rel} is stale: run scripts/generate_load_models.py'
        for fresh_png in sorted((out / name / 'materials' / 'textures').glob('*.png')):
            fresh = cv2.imread(str(fresh_png), 0)
            committed = cv2.imread(str(MODELS / name / 'materials' / 'textures' / fresh_png.name),
                                   0)
            assert committed is not None and np.array_equal(fresh, committed), \
                f'{fresh_png.name}: stale'


def test_every_mission_box_has_a_model_with_its_payload(regenerated):
    """The boxes of the default mission and of all variants (for example the racks mission)."""
    _, written = regenerated
    assert len(MISSIONS) >= 2, 'the variant missions (warehouse_mission_*.yaml) are not found'
    for mission in MISSIONS:
        for box in mission.boxes:
            if mission.joint_of(box.box_id):
                continue                      # a part of a joint load (see the test below)
            name = mission.load_model(box.box_id)
            assert written.get(name) == box.payload
            texture = cv2.imread(str(MODELS / name / 'materials' / 'textures' / f'{name}.png'), 0)
            assert cv2.QRCodeDetector().detectAndDecode(texture)[0] == box.payload


def test_variant_missions_use_new_box_ids():
    """A QR payload contains the destination: a box id in two missions would need two models."""
    seen = {}
    for path, mission in zip(gen.ALL_MISSIONS, MISSIONS):
        for box in mission.boxes:
            assert seen.setdefault(box.box_id, box.payload) == box.payload, \
                f'{box.box_id} has different payloads in the missions ({path.name})'


def test_texture_file_names_are_unique():
    names = [p.name for p in MODELS.glob('*/materials/textures/*.png')]
    assert names and len(names) == len(set(names))


def test_decoys_are_not_valid_mission_payloads(regenerated):
    _, written = regenerated
    mission_models = {m.load_model(b.box_id) for m in MISSIONS for b in m.boxes}
    mission_models |= {gen.model_name(j.load_id) for m in MISSIONS for j in m.joint_loads}
    for name, payload in written.items():
        if name not in mission_models:
            assert not MISSION.validate_payload(payload).valid, f'decoy {name} is valid'


def test_model_geometry_matches_load_config():
    sdf = ET.parse(MODELS / gen.model_name(MISSION.boxes[0].box_id) / 'model.sdf').getroot()
    cols = {c.get('name'): c for c in sdf.iter('collision')}
    assert set(cols) == {'deck', 'stringer_0', 'stringer_1', 'stringer_2', 'cargo'}
    load = MISSION.load
    ys = sorted(float(cols[f'stringer_{i}'].findtext('pose').split()[1]) for i in range(3))
    assert ys == pytest.approx(sorted(load.stringer_y))
    mass = float(sdf.find('.//inertial/mass').text)
    assert mass == pytest.approx(load.mass)
    label = [v for v in sdf.iter('visual') if v.get('name') == 'qr_label'][0]
    x, _, z = (float(v) for v in label.findtext('pose').split()[:3])
    assert x == pytest.approx(load.qr_center[0] + 0.001)
    assert z == pytest.approx(load.qr_center[2])


def test_a_joint_load_is_one_rigid_model_with_a_qr_code_for_each_part(regenerated):
    """The carry mission: one model, 2.4 m wide, a normal pallet footprint for each forklift."""
    _, written = regenerated
    mission = load_mission(gen.DEFAULT_MISSION.parent / 'warehouse_mission_carry.yaml')
    (jl,) = mission.joint_loads
    name = gen.model_name(jl.load_id)
    assert written[name] == ','.join(mission.box(b).payload for b in jl.parts)
    assert all(gen.model_name(b) not in written for b in jl.parts)       # no model of a part
    sdf = ET.parse(MODELS / name / 'model.sdf').getroot()
    cols = {c.get('name'): c for c in sdf.iter('collision')}
    assert len(cols) == 8                                 # deck, cargo and 3 stringers each half
    size = lambda n: [float(v) for v in cols[n].find('.//size').text.split()]    # noqa: E731
    assert size('deck') == pytest.approx([0.8, 2.4, 0.03])
    assert size('cargo') == pytest.approx([0.6, 2.2, 0.5])
    load, layout = mission.load, mission.joint_layout(jl)
    ys = sorted(float(cols[f'stringer_{i}'].findtext('pose').split()[1]) for i in range(6))
    expected = sorted(c + y for c in layout.offsets.values() for y in load.stringer_y)
    assert ys == pytest.approx(expected)                  # the pockets of each half: as one pallet
    assert float(sdf.find('.//inertial/mass').text) == pytest.approx(jl.mass)
    labels = [v for v in sdf.iter('visual') if v.get('name', '').startswith('qr_label')]
    assert len(labels) == 2
    for label, box_id in zip(sorted(labels, key=lambda v: v.get('name')), jl.parts):
        _, y, z = (float(v) for v in label.findtext('pose').split()[:3])
        assert y == pytest.approx(layout.offsets[box_id])
        assert z == pytest.approx(load.qr_center[2])
        texture = MODELS / name / 'materials' / 'textures' / f'{name}_{box_id.lower()}.png'
        decoded = cv2.QRCodeDetector().detectAndDecode(cv2.imread(str(texture), 0))[0]
        assert decoded == mission.box(box_id).payload


def test_a_heavy_box_has_a_model_with_its_mass_and_the_common_model_is_unchanged():
    heavy = [m for m in MISSIONS for b in m.boxes if m.box_mass(b.box_id) != m.load.mass]
    assert heavy, 'the heavy mission (warehouse_mission_heavy.yaml) is not found'
    for mission in heavy:
        for box in mission.boxes:
            mass = mission.box_mass(box.box_id)
            sdf = ET.parse(MODELS / mission.load_model(box.box_id) / 'model.sdf').getroot()
            assert float(sdf.find('.//inertial/mass').text) == mass
            common = ET.parse(MODELS / gen.model_name(box.box_id) / 'model.sdf').getroot()
            assert float(common.find('.//inertial/mass').text) == mission.load.mass
