"""
Mission configuration: load, validation and QR payload check (no ROS).

The YAML file (config/warehouse_mission.yaml) is the only source of the boxes, their
destinations and the warehouse places. All items that use these data use this module (the
perception node, the Gazebo scenario spawner and the task manager). Thus, there is exactly
one definition of a valid box, place or QR payload.

A box can name a transfer station with `via:`. The work is then two legs (a handover): the
first robot takes the load from its pickup to the station, the second one from the station to
the destination. The QR label always names the *final* destination, so the identity check is
the same on both legs (docs/handover_mission_plan.md).
"""

from dataclasses import dataclass, field
import math
import re

from typing import Optional

import yaml

ID_PATTERN = re.compile(r'^[A-Z][A-Z0-9_]{0,31}$')
PAYLOAD_SEPARATOR = ':'
QUIET_ZONE_MODULES = 4
V1_MODULES = 21


class MissionConfigError(ValueError):
    """The mission configuration is not valid."""


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Destination:
    dest_id: str
    pose: Pose2D
    surface_height: float
    face_offset: float
    # False: the QR code of a load on this platform is outside the field of view of the camera
    # (the camera at 2.0 m looks down; the code of a load on a deck above about 1 m is higher
    # than the top of the image from the staging pose). The placement is not verified by the
    # camera there (the lift effort and the LiDAR face check remain).
    camera_verify: bool = True


@dataclass(frozen=True)
class Box:
    box_id: str
    destination: str
    pickup: str
    # Transfer station of a handover (docs/handover_mission_plan.md). '' = one robot takes the
    # load from its pickup to its destination. With a station, the work is two legs: a robot
    # that reaches the pickup puts the load down at the station, a second robot takes it from
    # there to the destination. The QR label always names the *final* destination.
    via: str = ''
    mass: Optional[float] = None  # kg; None = the common load.mass

    @property
    def payload(self):
        return f'{self.box_id}{PAYLOAD_SEPARATOR}{self.destination}'


@dataclass(frozen=True)
class Leg:
    """One drive of one robot: pick the load up at `pickup_id`, put it at `destination_id`."""

    index: int            # 1-based; 0 = the whole trip of one robot (the station is ignored)
    pickup_id: str
    destination_id: str
    final: bool           # True: `destination_id` is the destination of the QR label
    count: int            # number of legs of this box (1 or 2)


@dataclass(frozen=True)
class PickupSurface:
    """A pickup place on a platform above the floor (a rack deck); the floor has none."""

    surface_height: float   # height of the deck (the pallet bottom rests on it)
    face_offset: float      # from the load pose to the front face of the platform along +x


@dataclass(frozen=True)
class LoadGeometry:
    pallet_depth: float
    pallet_width: float
    pallet_height: float
    deck_thickness: float
    stringer_width: float
    box_depth: float
    box_width: float
    box_height: float
    mass: float

    @property
    def qr_center(self):
        """QR symbol center in the load frame: the middle of the front (+x) face of the box."""
        return (self.box_depth / 2.0, 0.0, self.pallet_height + self.box_height / 2.0)

    @property
    def stringer_y(self):
        half = self.pallet_width / 2.0 - self.stringer_width / 2.0
        return (-half, 0.0, half)

    @property
    def pocket_width(self):
        """Clear width of each fork pocket between two stringers."""
        return self.pallet_width / 2.0 - 1.5 * self.stringer_width

    @property
    def pocket_height(self):
        return self.pallet_height - self.deck_thickness


@dataclass(frozen=True)
class JointLoad:
    """
    One rigid load that several forklifts lift together (docs/two_robot_carry.md).

    Each forklift lifts one part like a normal pallet: a part is a box of the mission, with its
    own pickup, destination and QR code. The parts stand side by side at the same yaw, `spacing`
    m apart (the body of a forklift is 0.98 m wide), at the pickups and at the destinations.
    """

    load_id: str
    parts: tuple          # box ids (the order of the file)
    mass: float           # kg, the whole load


@dataclass(frozen=True)
class JointLayout:
    """Where a joint load stands: the pose of its centre, the offset of each part (load y)."""

    pose: Pose2D
    offsets: dict         # box id -> offset along the load y axis (m)
    spacing: float        # m between the centres of two neighbours

    @property
    def span(self):
        return max(self.offsets.values()) - min(self.offsets.values())


# The pallet and the cargo of a joint load reach this far (m) over the outer parts.
JOINT_PALLET_OVERHANG = 0.2
JOINT_CARGO_OVERHANG = 0.2
# The staging poses of the parts of a joint load are navigated to this much wider apart (m).
JOINT_STAGE_SHIFT = 0.2
MIN_JOINT_SPACING = 1.1       # m: two forklifts side by side (body 0.98 m) with a gap


@dataclass(frozen=True)
class PayloadResult:
    """Result of the validation of a decoded QR payload against the mission."""

    valid: bool
    status: str           # ok | empty | invalid_characters | malformed | too_long |
    #                       unknown_box | unknown_destination | destination_mismatch
    reason: str           # text for persons, empty if valid
    box_id: str = ''
    destination_id: str = ''


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class MissionConfig:
    qr_edge_length: float
    max_payload_length: int
    load: LoadGeometry
    staging_gap: float
    fork_tip_offset: float
    home: Pose2D
    pickups: dict
    destinations: dict
    boxes: tuple          # mission sequence
    pickup_surfaces: dict = field(default_factory=dict)   # place id -> PickupSurface (not floor)
    joint_loads: tuple = ()                               # JointLoad
    # Transfer stations: floor places that are a pickup *and* a destination (a handover).
    transfers: tuple = ()

    def pickup_surface_height(self, place_id):
        """Height of the deck of a pickup place (0.0 = the load stands on the floor)."""
        s = self.pickup_surfaces.get(place_id)
        return s.surface_height if s is not None else 0.0

    def joint_of(self, box_id):
        """Return the JointLoad that has this box as a part, or None."""
        for jl in self.joint_loads:
            if box_id in jl.parts:
                return jl
        return None

    def is_joint_leader(self, box_id):
        """Return True if the box is the first part of its joint load (the leader's part)."""
        load = self.joint_of(box_id)
        return load is not None and load.parts[0] == box_id

    def joint_layout(self, jl):
        """Return the JointLayout of a joint load at its pickups."""
        return _joint_layout([self.pickups[self.box(b).pickup] for b in jl.parts], jl.parts)

    def joint_destination_layout(self, jl):
        """Return the JointLayout of a joint load at its destinations."""
        return _joint_layout([self.destinations[self.box(b).destination].pose
                              for b in jl.parts], jl.parts)

    def box_pickup_surface_height(self, box_id):
        return self.pickup_surface_height(self.box(box_id).pickup)

    # ------------------------------------------------------------------ legs (handover)

    def legs(self, box_id):
        """Return the legs of a box: one leg, or two legs through its transfer station."""
        b = self.box(box_id)
        if not b.via:
            return (Leg(1, b.pickup, b.destination, True, 1),)
        return (Leg(1, b.pickup, b.via, False, 2),
                Leg(2, b.via, b.destination, True, 2))

    def leg(self, box_id, index=0):
        """
        Return one leg of a box. index 0 = the whole trip of one robot (no handover).

        A box without a station has one leg, so index 0 and index 1 are the same drive. The
        fleet coordinator gives each leg to a robot of its own; a mission that one robot runs
        by hand uses index 0 and drives to the final destination directly.
        """
        b = self.box(box_id)
        if index == 0:
            return Leg(0, b.pickup, b.destination, True, 1)
        legs = self.legs(box_id)
        if not 1 <= index <= len(legs):
            raise KeyError(f'{box_id} has {len(legs)} leg(s), not a leg {index}')
        return legs[index - 1]

    def leg_pickup_staging(self, box_id, index=0):
        """Staging pose in front of the place where this leg picks the load up."""
        return self.staging_pose(self.pickups[self.leg(box_id, index).pickup_id])

    def is_transfer(self, place_id):
        return place_id in self.transfers

    def is_floor_destination(self, dest_id):
        """Return True if a destination puts the load on the floor (no platform, no deck face)."""
        d = self.destinations.get(dest_id)
        return d is not None and d.surface_height == 0.0

    def load_model(self, box_id):
        """
        Return the name of the Gazebo model of a box.

        A box that has its own mass (different from `load.mass`) has its own model, which
        carries the mass in its name. Thus the other missions keep the model of the common mass.
        """
        mass = self.box(box_id).mass
        if mass is None or mass == self.load.mass:
            return f'qr_load_{box_id.lower()}'
        return f'qr_load_{box_id.lower()}_{mass:g}kg'

    def box_mass(self, box_id):
        """Return the mass of a box in kg: its own `mass`, else the common load.mass."""
        for b in self.boxes:
            if b.box_id == box_id and b.mass is not None:
                return b.mass
        return self.load.mass

    def box(self, box_id):
        for b in self.boxes:
            if b.box_id == box_id:
                return b
        raise KeyError(box_id)

    @property
    def box_ids(self):
        return tuple(b.box_id for b in self.boxes)

    def staging_pose(self, place):
        """
        Robot base pose in front of a load pose (pickup or destination).

        The +x axis of the load (QR face) points to the aisle. The robot points in the opposite
        direction. Its fork tips are `staging_gap` in front of the front face of the pallet.
        """
        d = self.load.pallet_depth / 2.0 + self.staging_gap + self.fork_tip_offset
        return Pose2D(place.x + d * math.cos(place.yaw), place.y + d * math.sin(place.yaw),
                      wrap_angle(place.yaw + math.pi))

    def pickup_staging(self, box_id):
        return self.staging_pose(self.pickups[self.box(box_id).pickup])

    def destination_staging(self, destination_id):
        return self.staging_pose(self.destinations[destination_id].pose)

    def apart_from_partners(self, box_id, staging, destination=False, shift=JOINT_STAGE_SHIFT):
        """
        Return the staging pose of a part of a joint load, moved `shift` m away from its partners.

        The staging poses of two parts are 1.2 m apart (the forklifts are 0.98 m wide): Nav2 does
        not drive into a goal that has a forklift 0.22 m beside it. The robots navigate to the
        poses that are `shift` m wider apart (inside the tolerance of the staging pose), and the
        alignment of the load-handling skill closes the gap. A normal box keeps its pose.
        """
        load = self.joint_of(box_id)
        if load is None:
            return staging
        others = [self.destination_staging(self.box(b).destination) if destination
                  else self.pickup_staging(b) for b in load.parts if b != box_id]
        dx = staging.x - sum(o.x for o in others) / len(others)
        dy = staging.y - sum(o.y for o in others) / len(others)
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            return staging
        return Pose2D(staging.x + shift * dx / norm, staging.y + shift * dy / norm, staging.yaw)

    def validate_payload(self, payload):
        """Examine a decoded payload. It never raises. Bad input gives valid=False."""
        if payload is None or payload == '':
            return PayloadResult(False, 'empty', 'empty payload (QR not decoded)')
        if len(payload) > self.max_payload_length:
            return PayloadResult(False, 'too_long',
                                 f'payload longer than {self.max_payload_length} characters')
        if not payload.isascii() or not payload.isprintable() or any(c.isspace()
                                                                     for c in payload):
            return PayloadResult(False, 'invalid_characters',
                                 'payload contains non-ASCII, whitespace or control characters')
        parts = payload.split(PAYLOAD_SEPARATOR)
        if len(parts) != 2 or not all(ID_PATTERN.match(p) for p in parts):
            return PayloadResult(False, 'malformed',
                                 f'expected "<BOX_ID>:<DESTINATION_ID>", got {payload!r}')
        box_id, dest_id = parts
        known = {b.box_id: b for b in self.boxes}
        if box_id not in known:
            return PayloadResult(False, 'unknown_box', f'box {box_id} is not in the mission',
                                 box_id, dest_id)
        if dest_id not in self.destinations:
            return PayloadResult(False, 'unknown_destination',
                                 f'destination {dest_id} does not exist', box_id, dest_id)
        if known[box_id].destination != dest_id:
            return PayloadResult(
                False, 'destination_mismatch',
                f'{box_id} is assigned to {known[box_id].destination}, QR says {dest_id}',
                box_id, dest_id)
        return PayloadResult(True, 'ok', '', box_id, dest_id)


def _joint_layout(poses, parts):
    """Centre pose and offsets of parts that stand side by side (the load frame of the first)."""
    yaw = poses[0].yaw
    ux, uy = -math.sin(yaw), math.cos(yaw)                   # the load y axis in the map
    cx = sum(p.x for p in poses) / len(poses)
    cy = sum(p.y for p in poses) / len(poses)
    offsets = {b: (p.x - cx) * ux + (p.y - cy) * uy for b, p in zip(parts, poses)}
    ordered = sorted(offsets.values())
    spacing = min(b - a for a, b in zip(ordered, ordered[1:]))
    return JointLayout(Pose2D(cx, cy, yaw), offsets, spacing)


def _check_joint_places(poses, parts, where):
    """Check that the places of the parts have one yaw, one row (load y axis) and even gaps."""
    first = poses[0]
    for b, p in zip(parts, poses):
        if abs(wrap_angle(p.yaw - first.yaw)) > 1e-3:
            raise MissionConfigError(f'{where}: part {b} has another yaw than {parts[0]}')
        along_x = (p.x - first.x) * math.cos(first.yaw) + (p.y - first.y) * math.sin(first.yaw)
        if abs(along_x) > 1e-3:
            raise MissionConfigError(f'{where}: part {b} is not in one row with {parts[0]}')
    layout = _joint_layout(poses, parts)
    ordered = sorted(layout.offsets.values())
    gaps = [b - a for a, b in zip(ordered, ordered[1:])]
    if layout.spacing < MIN_JOINT_SPACING or max(gaps) - min(gaps) > 1e-3:
        raise MissionConfigError(f'{where}: the parts must be evenly spaced, at least '
                                 f'{MIN_JOINT_SPACING} m apart (got {gaps})')
    return layout


def _parse_joint_loads(data, boxes, pickups, destinations):
    joint, used = [], set()
    for i, entry in enumerate(data or []):
        where = f'joint_loads[{i}]'
        parts = tuple(_id(x, f'{where}.parts') for x in _require(entry, 'parts', where))
        jl = JointLoad(_id(_require(entry, 'id', where), f'{where}.id'), parts,
                       _number(_require(entry, 'mass', where), f'{where}.mass', positive=True))
        if len(parts) < 2 or len(set(parts)) != len(parts):
            raise MissionConfigError(f'{where}: parts must be two or more different boxes')
        by_id = {b.box_id: b for b in boxes}
        for b in parts:
            if b not in by_id:
                raise MissionConfigError(f'{where}: part {b} is not a box of the mission')
            if b in used:
                raise MissionConfigError(f'{where}: part {b} is part of another joint load')
            used.add(b)
        pick = _check_joint_places([pickups[by_id[b].pickup] for b in parts], parts,
                                   f'{where} pickups')
        dest = _check_joint_places([destinations[by_id[b].destination].pose for b in parts],
                                   parts, f'{where} destinations')
        # The load is one rigid body: each part keeps its offset in the load frame (the load
        # turns by the difference of the yaw of the places, so a part that was on the west
        # at the pickup may be on the east at the destination).
        for b in parts:
            if abs(pick.offsets[b] - dest.offsets[b]) > 1e-3:
                raise MissionConfigError(
                    f'{where}: part {b} is {pick.offsets[b]:.2f} m from the centre of the load '
                    f'at its pickup and {dest.offsets[b]:.2f} m at its destination (rigid body)')
        joint.append(jl)
    return tuple(joint)


# ---------------------------------------------------------------------------- loading

def _require(mapping, key, where):
    if not isinstance(mapping, dict) or key not in mapping:
        raise MissionConfigError(f'{where}: missing required key "{key}"')
    return mapping[key]


def _number(value, where, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise MissionConfigError(f'{where}: expected a finite number, got {value!r}')
    if positive and value <= 0:
        raise MissionConfigError(f'{where}: must be > 0, got {value}')
    return float(value)


def _id(value, where):
    if not isinstance(value, str) or not ID_PATTERN.match(value):
        raise MissionConfigError(f'{where}: invalid id {value!r} (expected {ID_PATTERN.pattern})')
    return value


def _pose(data, where):
    return Pose2D(*(_number(_require(data, k, where), f'{where}.{k}') for k in ('x', 'y', 'yaw')))


def parse_mission(data):
    """Validate a mission dict (from YAML) and return a MissionConfig."""
    if not isinstance(data, dict):
        raise MissionConfigError('mission file must contain a mapping')
    if _require(data, 'version', 'mission') != 1:
        raise MissionConfigError(f'unsupported mission version {data["version"]!r}')

    qr = _require(data, 'qr', 'mission')
    edge = _number(_require(qr, 'edge_length', 'qr'), 'qr.edge_length', positive=True)
    max_len = _require(qr, 'max_payload_length', 'qr')
    if not isinstance(max_len, int) or max_len < 3:
        raise MissionConfigError('qr.max_payload_length must be an integer >= 3')

    ld = _require(data, 'load', 'mission')
    pallet, box = _require(ld, 'pallet', 'load'), _require(ld, 'box', 'load')
    load = LoadGeometry(
        *(_number(_require(pallet, k, 'load.pallet'), f'load.pallet.{k}', positive=True)
          for k in ('depth', 'width', 'height', 'deck_thickness')),
        _number(_require(ld, 'stringer_width', 'load'), 'load.stringer_width', positive=True),
        *(_number(_require(box, k, 'load.box'), f'load.box.{k}', positive=True)
          for k in ('depth', 'width', 'height')),
        _number(_require(ld, 'mass', 'load'), 'load.mass', positive=True))
    if load.deck_thickness >= load.pallet_height:
        raise MissionConfigError('load: deck_thickness must be smaller than pallet height')
    if load.pocket_width <= 0:
        raise MissionConfigError('load: stringers leave no room for fork pockets')
    if load.box_depth > load.pallet_depth or load.box_width > load.pallet_width:
        raise MissionConfigError('load: box must fit on the pallet')
    # The printed label (symbol + quiet zone) must fit on the front face of the box. A
    # version-1 symbol (21 modules) is the smallest. Longer payloads make the quiet zone thinner.
    label = edge * (V1_MODULES + 2 * QUIET_ZONE_MODULES) / V1_MODULES
    if label > min(load.box_width, load.box_height):
        raise MissionConfigError(f'qr: label ({label:.3f} m incl. quiet zone) does not fit '
                                 f'on the {load.box_width} x {load.box_height} m box face')

    approach = _require(data, 'approach', 'mission')
    staging_gap = _number(_require(approach, 'staging_gap', 'approach'), 'approach.staging_gap',
                          positive=True)
    fork_tip = _number(_require(approach, 'fork_tip_offset', 'approach'),
                       'approach.fork_tip_offset', positive=True)

    home = _pose(_require(data, 'home', 'mission'), 'home')
    pickups, pickup_surfaces = {}, {}
    for k, v in _require(data, 'pickups', 'mission').items():
        pickups[_id(k, 'pickups')] = _pose(v, f'pickups.{k}')
        if 'surface_height' in v:
            height = _number(v['surface_height'], f'pickups.{k}.surface_height')
            if height < 0:
                raise MissionConfigError(f'pickups.{k}.surface_height: must be >= 0')
            if height > 0:
                pickup_surfaces[k] = PickupSurface(
                    height, _number(v.get('face_offset', 0.5), f'pickups.{k}.face_offset',
                                    positive=True))
        elif 'face_offset' in v:
            raise MissionConfigError(f'pickups.{k}: face_offset needs a surface_height')
    destinations = {}
    for k, v in _require(data, 'destinations', 'mission').items():
        verify = v.get('camera_verify', True)
        if not isinstance(verify, bool):
            raise MissionConfigError(f'destinations.{k}.camera_verify: expected true or false')
        destinations[_id(k, 'destinations')] = Destination(
            k, _pose(v, f'destinations.{k}'),
            _number(_require(v, 'surface_height', f'destinations.{k}'),
                    f'destinations.{k}.surface_height'),
            _number(_require(v, 'face_offset', f'destinations.{k}'),
                    f'destinations.{k}.face_offset', positive=True),
            verify)
    # Transfer stations (handover): a place on the floor that is both a pickup and a
    # destination. The first robot puts a load there, the second one takes it from there.
    transfers = []
    for k, v in (data.get('transfers') or {}).items():
        where = f'transfers.{k}'
        _id(k, 'transfers')
        if k in pickups or k in destinations:
            raise MissionConfigError(f'{where}: the id is already a pickup or a destination')
        # surface_height 0 (default): a marked place on the floor. surface_height > 0: a rack
        # deck (the lower deck under the pickup deck): the placement and the pickup use the
        # deck path of the racks, with a face_offset to the front face of the rack.
        height = _number(v.get('surface_height', 0.0), f'{where}.surface_height')
        if height < 0:
            raise MissionConfigError(f'{where}.surface_height: must be >= 0')
        face_offset = _number(v.get('face_offset', 0.5), f'{where}.face_offset', positive=True)
        verify = v.get('camera_verify', True)
        if not isinstance(verify, bool):
            raise MissionConfigError(f'{where}.camera_verify: expected true or false')
        pose = _pose(v, where)
        pickups[k] = pose
        if height > 0:
            pickup_surfaces[k] = PickupSurface(height, face_offset)
        destinations[k] = Destination(k, pose, height, face_offset, verify)
        transfers.append(k)
    if set(pickups) & set(destinations) - set(transfers):
        raise MissionConfigError('pickup and destination ids must be distinct')

    raw_boxes = _require(data, 'boxes', 'mission')
    if not isinstance(raw_boxes, list) or not raw_boxes:
        raise MissionConfigError('boxes: must be a non-empty list')
    boxes, used_pickups = [], set()
    for i, entry in enumerate(raw_boxes):
        where = f'boxes[{i}]'
        via = entry.get('via', '')
        b = Box(_id(_require(entry, 'id', where), f'{where}.id'),
                _id(_require(entry, 'destination', where), f'{where}.destination'),
                _id(_require(entry, 'pickup', where), f'{where}.pickup'),
                _id(via, f'{where}.via') if via else '',
                _number(entry['mass'], f'{where}.mass', positive=True)
                if 'mass' in entry else None)
        if b.box_id in {x.box_id for x in boxes}:
            raise MissionConfigError(f'{where}: duplicate box id {b.box_id}')
        if b.box_id in pickups or b.box_id in destinations:
            raise MissionConfigError(f'{where}: box id {b.box_id} collides with a place id')
        if b.destination not in destinations:
            raise MissionConfigError(f'{where}: unknown destination {b.destination}')
        if b.pickup not in pickups:
            raise MissionConfigError(f'{where}: unknown pickup {b.pickup}')
        if b.pickup in used_pickups:
            raise MissionConfigError(f'{where}: pickup {b.pickup} already holds another box')
        if b.via:
            if b.via not in transfers:
                raise MissionConfigError(f'{where}: via {b.via} is not a transfer station')
            if b.via in (b.pickup, b.destination):
                raise MissionConfigError(f'{where}: via {b.via} must differ from the pickup '
                                         'and from the destination')
        if b.pickup in transfers:
            raise MissionConfigError(f'{where}: a load does not start at the transfer station '
                                     f'{b.pickup}')
        if b.destination in transfers:
            raise MissionConfigError(f'{where}: {b.destination} is a transfer station, not a '
                                     'final destination')
        if len(b.payload) > max_len:
            raise MissionConfigError(f'{where}: payload {b.payload!r} exceeds '
                                     f'qr.max_payload_length')
        used_pickups.add(b.pickup)
        boxes.append(b)

    joint_loads = _parse_joint_loads(data.get('joint_loads'), boxes, pickups, destinations)
    for b in boxes:
        if b.via and joint_loads and any(b.box_id in jl.parts for jl in joint_loads):
            raise MissionConfigError(f'{b.box_id}: a part of a joint load has no handover')
    return MissionConfig(edge, max_len, load, staging_gap, fork_tip, home, pickups,
                         destinations, tuple(boxes), pickup_surfaces, joint_loads,
                         tuple(transfers))


def _read_yaml(path):
    with open(path, encoding='utf-8') as f:
        try:
            return yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise MissionConfigError(f'{path}: invalid YAML: {exc}') from exc


def read_mission_data(path, _seen=()):
    """
    Read a mission YAML file. `extends: <file>` (relative to this file) takes the file as the base.

    The keys of the extending file replace the same top-level keys of the base. A variant
    mission (other boxes, the same warehouse) needs only its `boxes`.
    """
    import os
    data = _read_yaml(path)
    base = data.get('extends') if isinstance(data, dict) else None
    if base is None:
        return data
    full = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(path)), str(base)))
    if full in _seen or os.path.abspath(path) in _seen:
        raise MissionConfigError(f'{path}: extends loop at {full}')
    merged = dict(read_mission_data(full, _seen + (os.path.abspath(path),)))
    merged.update({k: v for k, v in data.items() if k != 'extends'})
    return merged


def load_mission(path):
    """Load and validate a mission YAML file."""
    return parse_mission(read_mission_data(path))


def default_mission_path():
    """
    Return the mission file that all nodes use when they get no `mission_file` parameter.

    The environment variable FORKLIFT_MISSION_FILE overrides the installed default (the launch
    argument `mission:=racks` of multi_sim.launch.py sets it for all nodes of the launch).
    """
    from ament_index_python.packages import get_package_share_directory
    import os
    env = os.environ.get('FORKLIFT_MISSION_FILE', '')
    if env:
        return env
    return os.path.join(get_package_share_directory('forklift_task_manager'), 'config',
                        'warehouse_mission.yaml')
