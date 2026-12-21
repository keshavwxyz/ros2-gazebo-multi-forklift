# Two-level racks

The warehouse has two storage racks with **two levels** at the north wall. They test the
capability rules of the fleet: a low deck that both robots reach, and a high deck that only the
high-lift robot reaches.

```
y = 6.0   ─────────────── north wall ───────────────
          ┌──────┐  ┌────┐ ┌────┐ ┌────┐  ┌──────┐
y = 4.8   │RACK_W│  │SH_1│ │SH_2│ │SH_3│  │RACK_E│      front faces (LiDAR sees them)
          └──────┘  └────┘ └────┘ └────┘  └──────┘
x =        -5.2      -3.0    0.0    3.0     5.2
```

## Geometry (`warehouse.sdf`, model `north_racks`)

The worlds `warehouse_open.sdf` and `warehouse_columns.sdf` have the same racks.

| Part | Size | Why |
|---|---|---|
| Bay | 1.4 m wide (x), 1.2 m deep (y, 4.8 to 6.0) | the pallet is 0.8 x 0.8 m: 0.3 m free on each side and 0.3 m behind it |
| Lower deck | solid block, top at **0.30 m** | the Mecanum robot (lift 0.45 m) needs a fork top of 0.30 + 0.12 = 0.42 m |
| Upper deck | slab, top at **1.30 m** | clearance above a load on the lower deck: 1.25 − 1.00 = 0.25 m. The high-lift robot (2.0 m) needs 1.42 m |
| Posts | four, 0.08 m, 2.0 m high | at the corners (the gap between the front posts is 1.24 m) |

The front of the upper deck is flush with the lower block. The 2D LiDAR (0.12 m) sees that face
for both levels, thus the face check of the placement is the same as for `SHELF_01..03`. The load
pose is at y = 5.3 for both levels (the pallet front is 0.1 m behind the face, as on the shelves),
therefore the placement code did not change for the geometry. The racks are at x = ±5.2: the robot
at the staging pose needs a free turning circle of about 1.5 m, and the east rack (x = 6.8) would be
inside the circle for a rack at x = 5.8.

## Destinations (`warehouse_mission.yaml`)

| Destination | Pose x | Deck | Robots |
|---|---|---|---|
| `RACK_W_LOW` | −5.2 | 0.30 m | both |
| `RACK_W_HIGH` | −5.2 | 1.30 m | high-lift only |
| `RACK_E_LOW` | 5.2 | 0.30 m | both |
| `RACK_E_HIGH` | 5.2 | 1.30 m | high-lift only |

The coordinator estimates the fork height of a task as `surface_height + lift_margin` and gives
a task only to a robot with `max_lift_height` ≥ that value (`fleet.yaml`). Thus `RACK_*_HIGH` is
unassignable for the Mecanum robot without any extra rule. Tests: `test_fleet_config.py` and
`test_robot_types.py`.

## The racks mission

`warehouse_mission_racks.yaml` extends the default mission (`extends:`: only `boxes` differ):

| Box | From | To | Who |
|---|---|---|---|
| BOX_D | PICK_01 | `RACK_W_HIGH` | high-lift only |
| BOX_E | PICK_02 | `SHELF_02` | both |
| BOX_F | PICK_03 | `RACK_W_LOW` | both |

```bash
ros2 launch forklift_bringup multi_sim.launch.py mission:=racks start_mission:=true
```

`mission:=<name>` selects `warehouse_mission_<name>.yaml`, or a path. The launch sets the
environment variable `FORKLIFT_MISSION_FILE`, which `default_mission_path()` reads (all nodes of
the launch use it). The QR payload of a box contains its destination, thus the variant has its own
box ids and its own Gazebo load models (`qr_load_box_d..f`, made by
`src/forklift_simulation/scripts/generate_load_models.py`, which now covers all variants).

## The camera and the upper deck

* **The camera is on the fork carriage** (`sensors.camera.on_lift: true`, `forklift_params.yaml`).
  With the lift down it is where the old fixed camera was (2.0 m, 40° down). It rises with the
  forks. A load on the forks, or on a deck at the fork height, is therefore always in the same
  place of the image: the QR code of a load at 1.70 m is seen as well as one on the floor
  (the fixed camera could not see it: from the staging pose it was above the top of the image).
  Floor pickups are unchanged (the forks are at the insertion height, 0.02 m).
* **Verification order.** On a deck above 0.35 m (`verify_raised_above`) the camera checks the
  load *before* the forks go down. If they went down first, the camera would go down with them and
  the code would leave the image. On a lower deck the forks go down while the camera collects
  detections, as before. `camera_verify: false` (a destination option) still skips the check, with
  `NaN` errors; no destination uses it now.
* **Two codes in the image.** A load on the lower deck of the same rack is also in the image. The
  OpenCV locator often finds *no* symbol when two are in the view, one above the other or side by
  side (the load on the upper deck was placed correctly but the check failed in 4 of 7 runs; the
  two decoy pallets of the perception test were not found either, after the camera moved 2 cm).
  Fixes: the detector searches four overlapping parts of the image (upper, lower, left, right)
  when the full image gives nothing (`_locate_in_tiles`; about 20 ms, on every third frame while
  nothing is found, on every frame after a find), and the load handler prefers the expected box
  among the detections (`choose_detection`; two loads one above the other have the same lateral
  offset). A `cv2.error` of the single-symbol locator (convexHull) was not caught and stopped the
  `qr_detector` node: it is caught now.
* **Pickups from a rack work** (mission `racks_pick`, below). See "Pickup from a deck".
* **The east rack works since the robots make way (mission `racks_east`).** The staging pose of
  `RACK_E_*` (5.2, 2.72) is 2.7 m north of the home of the Mecanum robot (5.0, 0.0). Before, a
  robot that came from the pickup row had to pass the side of the parked robot, the collision
  monitor (footprint with the long forks) stopped it for about 90 s, and the placement skill timed
  out in `align` (seen with the high-lift robot, twice). The parked robot has no task and stands
  in the way: it now goes to a free place beside the way (`docs/multi_robot_coordination.md`,
  "Make way"). `racks_east` (BOX_J to the upper deck, BOX_K to the lower deck, BOX_L to a shelf):
  3 of 3 runs, 130.5 to 138.2 s, one conflict and one pull over per run, no deadlock. The same
  holds for a robot that must reach the west rack while the other robot is parked at (-6, 0).
  The racks mission (`BOX_E` to `SHELF_02`) did not change.
* **Two robots at one rack.** The two decks of a rack have one staging pose and one zone
  (`build_zones`). The coordinator gives a second task that needs the same zone to the second
  robot only when the first robot has finished at it (`zone_busy`). `BOX_D` (upper deck) and
  `BOX_F` (lower deck) of the racks mission are therefore done one after the other: 145 to 152 s,
  0 conflicts (before this: 149 to 273 s, up to 15 conflicts, one pallet fell to the floor).

## Pickup from a deck (`mission:=racks_pick`)

A box can start on a rack deck. The pickup places `PICK_RACK_{W,E}_{LOW,HIGH}`
(`warehouse_mission.yaml`) have the pose of the rack slot and a `surface_height` and a
`face_offset` (distance to the front face of the rack). A pickup without `surface_height` stands
on the floor as before. `warehouse_mission_racks_pick.yaml`:

| Box | From | To | Who |
|---|---|---|---|
| BOX_G | `PICK_RACK_W_HIGH` (1.30 m) | `SHELF_01` | high-lift only (fork top 1.42 m) |
| BOX_H | `PICK_RACK_W_LOW` (0.30 m) | `SHELF_03` | both |
| BOX_I | `PICK_02` (floor) | `SHELF_02` | both |

What changes in the pickup skill when the box is on a deck (`pickup_heights()`):

1. The forks go to the **deck height** + the insertion height (the camera is on the carriage, thus
   it looks at the load from the same relative position as on the floor; the mission manager
   already moves the forks there while Nav2 drives: `handling/prepare` = `pickup:<place>`).
2. The robot aligns as on the floor. Before the insertion it measures the front face of the rack
   with the LiDAR (at 0.12 m it sees the lower block, the deck above is flush with it) and checks it
   against the map. It **shortens the insertion** so that the mast stays 2 cm from the face (0.5 to
   5.5 cm in the runs; the same rule as in the placement).
3. The forks lift the pallet **5 cm off the deck** (`place_clearance`), the lift effort verifies
   the load, the robot moves out of the rack with the forks high, and only then they go down to the
   transport height (`lower_for_transport`).
4. The coordinator takes the highest of the pickup deck and the destination deck for the fork height
   of a task (`lift_height` of the allocator): `BOX_G` is only possible for the high-lift robot.
5. Gazebo spawns a box that starts on a deck 2 mm above it (`box_pickup_surface_height`).

## The map

`maps/warehouse.pgm` was made by SLAM before the racks existed. The outline of both racks (front
face and sides, inside unknown like the shelves) is drawn into the image. Run
`scripts/build_map.py` to replace it with a scan of the real world. The maps
`warehouse_open.pgm` and `warehouse_columns.pgm` come from `warehouse.pgm`
(`src/forklift_simulation/scripts/make_open_world.py`) and have the same rack outlines.

## Results (Gazebo, 2026-11-28, three runs, ground truth of the simulator)

`mission:=racks` with the detector fix: **3/3 boxes delivered in each run** (149 s, 273 s,
170 s; 4, 15 and 4 conflicts, all resolved; no coordinator crash, no camera failure).

| Box | Destination | Robot | Distance to the target (3 runs) | Height of the pallet bottom |
|---|---|---|---|---|
| BOX_D | `RACK_W_HIGH` | forklift_1 (high-lift) | 3.6, 4.1, 7.9 cm | 1.300 m |
| BOX_E | `SHELF_02` | either | 3.4, 3.2, 2.6 cm | 0.250 m |
| BOX_F | `RACK_W_LOW` | forklift_2 (Mecanum) | 4.7, 8.0, 6.0 cm | 0.300 m |

The allocator gave `BOX_D` to the high-lift robot (the only one that reaches 1.42 m). The camera
checks the upper deck now (the placement error of the task is a number, not `NaN`). The errors are
about the same as on the shelves (about 5 cm). Before the fixes, two other failures showed in the
runs: the coordinator crashed once (`None` navigation goal handle in `dispatch`, fixed) and the
camera check of the upper deck failed in 4 of 7 runs (two codes in the image, fixed). One more failure was seen once and not investigated: the pickup of `BOX_D` stopped with `REAR_BLOCKED` (the rear LiDAR saw the other robot). The 273 s run
is slow because of conflicts at the shared west rack (one rack, one staging pose, two robots).
Three runs are not statistics.

### Pickup from a deck (Gazebo, 2026-11-28)

`mission:=racks_pick`. Before the traffic fixes (zone logic without the priority rules): **2 of 4
runs** delivered all boxes. The pickups from both decks worked in all four runs (the load is
lifted off the deck, taken out of the rack and lowered; 0.5 to 5.5 cm of shortened insertion).
Two runs failed after the pickup, in the traffic of the two robots: one traffic jam of 170 s,
and one pallet placed 67 cm and 11 deg off `SHELF_01` while the coordinator paused and resumed
the robots in turns for 40 s ("cyclic wait broken", about 30 pause and resume pairs). The west
rack stands behind `SHELF_01` in the same aisle: a robot on the way to `PICK_RACK_W_*` crosses
the zone of `SHELF_01`, and the old zone logic paused the robot that held and used the zone.

After the traffic fixes (`docs/multi_robot_coordination.md`: strict priority, one decision for
each pair, waiting before the zone, one zone for the decks of a rack, tasks of one zone one after
the other): **8 of 8 runs delivered 3/3 boxes** (five runs: 183 to 190 s; a later check of three
runs with the last fix: 182, 201 and 204 s; 8 to 15 conflicts, all resolved). Distance to the
target 0.1 to 9.2 cm. The `racks` mission: 145, 152 and 149 s with 0 conflicts. The baseline
mission: 117 s, 0 conflicts. An intermediate version (shared zones and the rear decision, but no waiting of the tasks) failed once in
three `racks` runs (two robots with a load at one rack, a pallet fell to the floor), which led to the last fix.
No statistics yet: a few runs for each mission.
