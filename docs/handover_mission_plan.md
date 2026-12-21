# Plan: pallet handover mission (scenario B)

Status (2026-12-20): **built, not yet measured in Gazebo.** The mission runs with
`world:=big mission:=big_handover`. Everything in sections 3 and 5 up to step 6 is in the
repository and has unit tests; steps 7 and 8 (the runs in Gazebo and the comparison with the
baseline) are the work that is left. Numbers marked *estimate* are still not measured.

## 1. The mission

Three pallets stand **side by side on the upper deck** of one rack row (deck height 1.30 m, three
neighbouring bays, QR faces to the aisle). Only the high-lift robot reaches that height (fork top
1.30 + 0.12 = 1.42 m; the fast Mecanum robot has a 0.45 m lift). The three pallets must go to a
**far destination** (for example the dock ramps `OUT_1..OUT_3` at the south wall of the big hall,
deck 0.25 m). The Mecanum robot is much faster (Nav2 1.3 m/s against 1.0 m/s, MPPI with lateral
motion) but cannot reach the rack.

Therefore the work is split in two legs for each pallet:

| Leg | Robot | From | To |
|---|---|---|---|
| 1 | `forklift_1` (high-lift, differential) | upper deck of the rack | **transfer station** (a marked place on the floor) |
| 2 | `forklift_2` (Mecanum, fast) | transfer station | final destination (far away) |

In the hall of the project the three pallets stand on the upper deck of `A1`, `A2` and `A3`
(x = -11, -8, -5 m at y = 6.6 m), the stations are `TRANSFER_1` (-12.0, 3.0) and `TRANSFER_2`
(-9.0, 3.0), and the destinations are the dock ramps `OUT_1..OUT_3` in the east. The QR face of
a station looks south, so both robots approach it from the south and the fast robot never
stands in the rack aisle.

The high-lift robot does not drive to the far destination, and the fast robot never goes to the
rack. The legs overlap in time (a pipeline): while `forklift_2` carries pallet 1 to the dock,
`forklift_1` already takes pallet 2 from the rack.

```
time ->
forklift_1  [take 1][drive][place 1][back][take 2][drive][place 2][back][take 3][drive][place 3]
forklift_2                          [pick 1][ ----- drive ----- ][place 1][back][pick 2][ ... ]
```

Why this is interesting (to be measured, not assumed): the high-lift robot travels only the short
way rack -> station, and the fast robot travels the long way. For three high loads and a 13 m way
the first estimate is about 25 % less time (230 s against 300 s). It was never measured. The
benefit appears only if the way is long, which is why the big hall (`world:=big`) is the place for
this mission.

## 2. What the code already does (checked in the repository)

* **Pickup from a deck and placement on a deck.** `PICK_*` places with `surface_height` and
  `face_offset`; the high-lift robot takes a pallet from 1.30 m (`warehouse_mission_racks_pick.yaml`,
  `big_out`: BOX_U from `PICK_B6_HIGH`). See [racks.md](racks.md).
* **Allocation by capability.** `fleet.yaml` gives `max_lift_height`, `max_load_kg`, `speed`,
  `handling_time`; the allocator only gives a task to a robot that can lift to the pickup and the
  destination height. A pallet from 1.30 m is possible only for `forklift_1`
  ([multi_robot_coordination.md](multi_robot_coordination.md)).
* **A task is one leg.** `forklift_fleet/registry.py`: `Task(box_id, pickup_id, destination_id)`,
  states, owner, attempts, `qr_destination_id`. The coordinator sends one task to a robot as a
  `RunMission` goal.
* **Zones, conflicts and people.** Zone reservations, pull-over rules and the human guard work
  for two robots and for roaming people.
* **Boxes and places come from YAML** (`extends:` a base mission), pallet models and the world
  come from scripts: [adding_places_and_maps.md](adding_places_and_maps.md).
* **Regression tool.** `scripts/regress.py --mission <name> --world big --people 3`.

## 3. What was missing, and where it is now

1. **A task with two legs.** *Built.* `forklift_fleet/registry.py`: one task for each leg
   (`task_<box>_L1`, `task_<box>_L2`) with `leg`, `legs_total`, `final`, `predecessor` and
   `successor`. Leg 2 starts in the new state `PENDING` and becomes AVAILABLE when leg 1 is
   DELIVERED, that is when the camera of the first robot has verified the pallet at the
   station. A leg 1 that ends FAILED or HELD puts leg 2 in the same state; a *retry* of leg 1
   leaves leg 2 waiting. A box counts as delivered when its last leg is delivered
   (`delivered_boxes()`), so `MISSION_COMPLETE: delivered 3/3` still counts pallets, not legs.
2. **A transfer station place.** *Built.* The mission YAML has a new section `transfers:`
   (`mission_config.py`). A station is one place that is a pickup **and** a destination on the
   floor, so both legs use the same pose, the same staging pose and the same zone.
   `make_big_world.py` writes `TRANSFER_1..2` of the big hall with a blue floor marking, keeps
   the stock away from them, and `test_big_world.py` checks the free floor, the room to turn
   and the 3 m between the stations. The placement skill got a floor mode: a destination with
   `surface_height: 0` has no platform face, so the LiDAR face check, the depth correction and
   the insertion limit from the measured face are skipped and the pose of the map is used
   (`load_handler.py`). The fork set-points need no change (`fork_heights` works at 0 m).
3. **Leg-aware allocation.** *Built, and it needed no new rule.* A leg is a task like any
   other, so the cost model of `allocator.py` decides: leg 1 starts at 1.30 m, which only
   `forklift_1` can lift, and no plan can give it to the Mecanum robot; leg 2 starts on the
   floor, both robots can do it, and the faster one that is free gets it. Leg 2 is not planned
   at all while it is PENDING, so `forklift_2` is never sent to an empty station.
   `test_handover_allocation.py` checks each of these with the real `fleet.yaml` and mission
   files. The handover-or-solo *decision* is made by the mission file (a box has a `via` or it
   has none), not by the allocator: the planner compares the two in the test (300 s against
   356 s of makespan with the speeds of `fleet.yaml`, an estimate, not a measurement).
4. **Identity check at the second pickup.** *Built, unchanged on purpose.* The label keeps the
   final destination (`BOX_R:OUT_1`), so `validate_payload` is the same on both legs and the
   mission file refuses a label that names a station. What changed is where the load *goes*:
   the mission manager follows the label only on the last leg (`leg_destination()`), and on
   leg 1 it drives to the station instead. The placement skill accepts the station of a box as
   well as its destination, and the pickup skill takes the place of the leg from the goal
   (`PickupLoad.pickup_id`), so the location check at leg 2 compares the pallet with the
   station and not with the rack deck.
5. **Zone traffic at the station.** *Built from the parts that existed.* The station is one
   place, so the zones of the coordinator already give it one zone: a robot waits while the
   other works there (`zone_busy`). A second rule was added for a station that two boxes share:
   `station_occupied()` holds back the first leg of the next box while a pallet still stands at
   that station (its second leg is not picked up yet). With one station for each box the rule
   never fires and the two legs overlap fully.
6. **Mission accounting.** *Built.* The fleet counts boxes, not legs, and the final message
   adds the state and the owner of every leg. The mission record (`~/.ros/forklift_missions`)
   and `FleetStatus/TaskState` carry `leg` and `legs_total`, so a run can be read leg by leg.
   `regress.py` needs no change: it compares each load with the destination of its box.
7. **Fleet estimates.** *Open.* `speed` and `handling_time` in `fleet.yaml` are still the
   estimates of 2026-11-26 (0.5 / 0.6 m/s) while Nav2 runs at 1.0 / 1.3 m/s (80 % while
   loaded). They only order the plan here (both legs are compared with the same numbers), but
   the predicted times are wrong until they are measured again.

## 4. Mission definition (as built)

The stations belong to the hall, so `make_big_world.py` writes them into
`warehouse_mission_big.yaml` with the other places:

```yaml
transfers:
  TRANSFER_1: {x: -12.0, y: 3.0, yaw: -1.5708}
  TRANSFER_2: {x: -9.0, y: 3.0, yaw: -1.5708}
```

A place under `transfers:` is a pickup and a destination at the same pose, on the floor
(`surface_height` 0). `warehouse_mission_big_handover.yaml` adds only the boxes:

```yaml
extends: warehouse_mission_big.yaml
boxes:
  - {id: BOX_R, destination: OUT_1, pickup: PICK_A1_HIGH, via: TRANSFER_1}
  - {id: BOX_S, destination: OUT_2, pickup: PICK_A2_HIGH, via: TRANSFER_2}
  - {id: BOX_X, destination: OUT_3, pickup: PICK_A3_HIGH, via: TRANSFER_1}
```

* Three neighbouring bays of one row (`A1`, `A2`, `A3`: x = -11, -8, -5 m at y = 6.6 m, 3 m
  apart) hold the pallets on the upper deck. The simulation puts a pallet on a deck at the
  start (`box_pickup_surface_height`), so nothing else has to be set up.
* Two stations, not one: with two of them the legs overlap without waiting. The third box uses
  the station of the first one again, which is the case that `station_occupied()` holds back
  until that station is free. The stations are 3 m apart, like every other row of places, and
  2.0 m or more of free floor is around each staging pose (checked in `test_big_world.py`).
* The station stands south-west of rack row A and west of the home of `forklift_1` (-6, 0):
  leg 1 is about 3.5 m of driving, leg 2 about 15 m to the dock ramps in the east.
* `warehouse_mission_big_handover_solo.yaml` is the baseline: the same three pallets, the same
  labels, no `via`, so `forklift_1` drives the whole way alone (section 6).
* Running the handover mission by hand on one robot (`ros2 action send_goal /forklift_1/mission/run
  ... "{leg: 0}"`, the default) also drives pickup -> destination directly: leg 0 means "the
  whole trip", and the station is ignored. The coordinator sends `leg: 1` and `leg: 2`.

### Variant: handover on the rack (`mission:=big_handover_deck`, 2026-12-21)

The transfer place can also be the **lower deck of the same bay**: `transfers:` entries may now
have `surface_height` (0.30) and `face_offset`, so a place is a rack deck. In
`warehouse_mission_big_handover_deck.yaml` each pallet goes from the upper deck (`PICK_A1_HIGH`)
to `HAND_A1_LOW` (the lower deck of A1) and from there to the ramp. The high-lift robot does not
drive between the two legs; the Mecanum robot reaches 0.30 m (fork top 0.42 m, lift 0.45 m).
`make_big_world.py` keeps the lower decks free of stock (it reads `via: HAND_<deck>`). Each box
has its own place, so no box waits for a station, and a waiting pallet stays inside the rack.

Gazebo, big hall, no people (`regress.py`):

| Mission | Result | Mission time |
|---|---|---|
| `big_handover_deck` | 2 of 2 (worst 9.2 and 2.5 cm), then 1 of 1 failed after the merge with per-box-mass: forklift_1 at the ramp `OUT_1` (face 12.5 cm off the map, then 8.7 cm lateral) | 308 s, 301 s |
| `big_handover` (floor stations) | 1 of 3: once a pallet at `TRANSFER_2` was found 0.62 m / 17 deg off (cause not known; the stations are 3 m apart), once the mission stopped after a pause and resume 0.1 s apart (solved, see below) | 332 s (the passing run) |
| `big_handover_solo` | 1 of 1 | 340 s |

The handover on the rack is about 10 % shorter than solo in these few runs; this is not enough runs
to be sure. With people it was only watched, not measured. The third pallet is usually taken to
its ramp by `forklift_1` (`forklift_2` is busy), so the allocator does not force the second
robot for leg 2. The failures at the end are the known lateral/depth error of AMCL at the dock
ramps (see [testing.md](testing.md)), not the handover.

**Pause and resume 0.1 s apart (solved).** A robot that gives way is paused and resumed within
0.1 s; the state ended as `INTERRUPTED` after the state machine was already back in it, and the
mission failed with the pallet on the forks (`mission_node.py`, `run_mission`). Now the state runs
again (not for a manipulation). It is not measured whether this solves all cases.

## 5. Build order (state on 2026-12-20)

1. [x] **Floor placement and pickup at a free place.** The placement skill has a floor mode (no
   platform face). Not yet seen in Gazebo: this is the first thing to watch in step 7.
2. [x] **Registry with legs** (`test_registry.py`: leg 2 waits, a failed or held leg 1 stops it,
   a retry of leg 1 does not release it, a box is delivered when its last leg is).
3. [x] **Mission configuration** (`transfers:` and `via:`, `test_mission_config.py`: the legs,
   leg 0, the label of both legs, a shared station, and the files of the big hall).
4. [x] **Allocator for legs** (`test_handover_allocation.py` with the real `fleet.yaml`).
5. [x] **Station zone and conflicts** (one zone for the station because it is one place, plus
   `station_occupied()` for a shared station; no fake-robot test yet, see below).
6. [x] **QR identity rule** (the label keeps the final destination; `test_mission_config.py`).
7. [ ] **Gazebo, no people**, `python3 scripts/regress.py --mission big_handover --world big
   --runs 4 --people 0`. Watch: the placement on the floor, the pickup at the station, and
   whether the pallet that waits is pushed.
8. [ ] **Gazebo with 3 people** (`--people 3`), then `--mission big_handover_solo` for the
   comparison (at least 5 runs of each).
9. [x] Pages updated: [multi_robot_coordination.md](multi_robot_coordination.md),
   [mission.md](mission.md), [testing.md](testing.md), [PROJECT_PLAN.md](PROJECT_PLAN.md),
   [load_handling.md](load_handling.md) and the README table.

Still open from this list: a fake-robot test of the coordinator for the handover (the parts
below it have unit tests, the node itself is only tested by the runs in Gazebo), and the two
measurement steps.

## 6. How to judge the result (acceptance)

* 3 of 3 pallets delivered within 10 cm and 5 deg of the final target in at least 8 of 10
  regression runs without people, and in at least 7 of 10 with 3 roaming people (the carry
  mission without people passes 6 of 6, with people 17 of 20; use the same style of numbers).
* No contact with a person or a robot; the pallet at the station is never pushed (check against
  ground truth: the pallet moves less than 3 cm while it waits).
* Time of the whole mission with handover **against** the solo baseline, same pallets, same
  runs; the report says which is faster and by how much, also if the answer is "the handover is
  not faster". At least 5 runs of each; give the median and the range, not one run.
* The decision rule of the allocator is tested with a short way (it should not use the handover)
  and a long way (it should).

## 7. Risks

* **The placement skill on the floor.** *Handled in the code, not yet seen in Gazebo.* A
  destination with `surface_height: 0` skips the LiDAR face check, the depth correction and the
  insertion limit that the measured face gives, and uses the pose of the map. The placement
  error at a station is therefore the localization error of the robot (a few cm; at the ramps
  the face check used to correct it). The camera still verifies the pallet, which is what
  releases the second leg, so a bad placement shows up as `PLACEMENT_NOT_VERIFIED` and not as a
  pallet that the second robot cannot find.
* **Fork height of `forklift_1` while it drives to the station** with a pallet taken from 1.30 m
  (it lowers the forks to the transport height after leaving the rack, as for any pickup from a
  deck; the 80 % speed limit for a loaded robot applies).
* **Waiting pallets and the planners.** A pallet on the floor appears in the costmaps. The route of
  `forklift_2` must not be blocked by the pallet of the next leg.
* **People.** The human guard stops a robot near a person (radius 2.5 m). A person standing near
  the station stops both robots: the pipeline waits; give the mission a timeout and test it.
* **The pickup staging fragility.** The joint-carry runs showed that the leader sometimes stops
  at a wrong staging pose and cannot see the QR code; a retry looks again from the same place
  (open problem, see [PROJECT_PLAN.md](PROJECT_PLAN.md)). The second leg has the same pickup
  step on the floor, so it can fail in the same way.
* **Lateral AMCL bias at the ramps (+5 to +6 cm).** It affects the final placement at `OUT_*`
  (the same as in `big_out`).

## 8. Out of scope here

A station with a conveyor, a pallet that is rotated, handover in the other direction
(floor to rack), and the second robot that comes from the other side of the pallet (a QR code on
both faces: later).
