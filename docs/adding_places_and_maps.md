# How to add pickups, destinations, boxes and a bigger map

This page is for a team member who wants to change the **warehouse** (more places, more boxes, a
bigger hall) and not the robot software. Every step says what to edit, what must agree with what,
how to check it, and which error message you get if you forget a step.

Read the short version first, then the steps that you need.

## The short version

* The **mission file** (`src/forklift_task_manager/config/warehouse_mission*.yaml`) is the only
  place where pickups, destinations and boxes are defined. All code reads it: the task manager,
  the fleet coordinator (the zones around the places), the perception (the QR payloads) and
  the simulator (which loads are spawned where).
* Three things outside the mission file must **agree** with it. Nothing generates them for
  you (except the load models, which have a script):

  | Thing | File | Must agree with the mission file about |
  |---|---|---|
  | The world | `src/forklift_simulation/worlds/warehouse*.sdf` | a physical platform at each destination, a floor marking at each pickup |
  | The map | `src/forklift_navigation/maps/warehouse*.pgm/.yaml` | the outline of every platform, wall and rack (the robots localise with it) |
  | The load models | `src/forklift_simulation/models/qr_load_*` | one model for each box id, with the QR code of `<box>:<destination>` |

* After every change: run the checks of [section 7](#7-check-your-change). They fail with a clear
  message if a part is missing.
* **Do not change** the Python code of the robots for any of this. If a layout needs a code change
  (for example a platform higher than 0.35 m, or a load that two robots carry), ask the software
  team ([section 8](#8-what-needs-a-review-by-the-software-team)).

## 1. The coordinates (read this once)

* All coordinates are in the **map frame**, which is the same as the Gazebo **world frame**:
  x east, y north, metres, yaw in radians (0 = east, +1.5708 = north).
* A place (pickup or destination) is given by the pose of the **load frame**: the centre of the
  pallet footprint on the floor (or on the platform deck), with **+x pointing out of the
  face that has the QR code**, toward the aisle from which the forklift comes.
  * Pickups in the south row (y = −4.6) have `yaw: 1.5708`: the QR face points north, the
    forklift comes from the north.
  * Destinations on the north platforms (y = 5.3) have `yaw: -1.5708`: the QR face points south.
* The robot does not stand at that pose. It first drives to the **staging pose**, in front of the
  load, along the +x axis of the load frame:

  `staging distance = pallet depth / 2 + staging_gap + fork_tip_offset = 0.40 + 0.80 + 1.38 = 2.58 m`

  (`approach.staging_gap` and `approach.fork_tip_offset` are in the mission file, the pallet depth
  is `load.pallet.depth`). The robot points at the load. Example: for `SHELF_02` at
  (0.0, 5.3, −90°) the +x axis of the load points south, so the robot stands at
  (0.0, 5.3 − 2.58) = (0.0, 2.72) and faces north, toward the platform. The tolerance of the
  staging pose is about 10 cm; then the load-handling skill aligns with the camera.
* The staging pose, not the load pose, must be reachable: **free floor** with a turning circle
  (see section 6).

## 2. Add a pickup, a destination and a box (normal pallet)

A box needs: a pickup (where the pallet waits), a destination (the platform), the box entry that
joins them, a Gazebo model of the pallet with its QR code, a platform in the world, and the
outline of that platform in the map.

### Step 1: the mission file

Edit your own variant file (do not edit `warehouse_mission.yaml`: the other missions and the
tests use it). Copy `warehouse_mission_racks_east.yaml`. A variant has `extends:
warehouse_mission.yaml` and only the keys that change. **A key that you write replaces the same
top-level key of the base file as a whole** (`read_mission_data` in `mission_config.py`):
if you write `pickups:` you must list **all** the pickups that you want, the old ones too. (The
base file also has the places of the two-level racks, `PICK_RACK_*` and `RACK_*`: copy them if
your mission needs them.)
(`warehouse_mission_carry.yaml` does exactly this: it lists only its own places, the old shelves
are not in that mission.) So copy the complete `pickups`, `destinations` and `boxes` blocks into
your file and add your lines:

```yaml
# src/forklift_task_manager/config/warehouse_mission_mytest.yaml
extends: warehouse_mission.yaml

pickups:
  PICK_01: {x: -3.0, y: -4.6, yaw: 1.5708}        # (the old ones that you need, copied)
  PICK_02: {x: 0.0,  y: -4.6, yaw: 1.5708}
  PICK_03: {x: 3.0,  y: -4.6, yaw: 1.5708}
  PICK_04: {x: 6.0,  y: -4.6, yaw: 1.5708}        # NEW

destinations:
  SHELF_01: {x: -3.0, y: 5.3, yaw: -1.5708, surface_height: 0.25, face_offset: 0.5}
  SHELF_02: {x: 0.0,  y: 5.3, yaw: -1.5708, surface_height: 0.25, face_offset: 0.5}
  SHELF_03: {x: 3.0,  y: 5.3, yaw: -1.5708, surface_height: 0.25, face_offset: 0.5}
  SHELF_04: {x: 6.0,  y: 5.3, yaw: -1.5708, surface_height: 0.25, face_offset: 0.5}   # NEW

boxes:
  - {id: BOX_A, destination: SHELF_01, pickup: PICK_01}
  - {id: BOX_D, destination: SHELF_04, pickup: PICK_04}    # NEW
```

Fields of a destination:

| Field | Meaning | Normal value |
|---|---|---|
| `x, y, yaw` | load frame after the placement (see section 1) | platform centre, `yaw: -1.5708` for a north platform |
| `surface_height` | height of the platform deck above the floor, m | 0.25 (0.30 lower rack deck; above 0.35 m needs a review, section 8) |
| `face_offset` | distance from the load frame to the **front face of the platform**, along the load +x axis | 0.5 for a platform 1.0 m deep whose centre is the load pose |
| `camera_verify` | optional, `false` = the placement is not checked by the camera | omit |

A pickup has `x, y, yaw` only (on the floor). A pickup on a rack deck also has `surface_height`
and `face_offset`: see `docs/racks.md`.

Rules that the validation (`mission_config.py`) enforces, with the error you get:

| Rule | Error text (start) |
|---|---|
| a place id is used by only one of pickups and destinations | `pickup and destination ids must be distinct` |
| each box has a known destination and pickup, an id that is not a place id, a unique id | `boxes[i]: unknown destination ...`, `unknown pickup`, `duplicate box id`, `collides with a place id` |
| **one pickup holds one box** | `pickup PICK_x already holds another box` |
| the payload `<box>:<destination>` is at most 64 characters | `exceeds qr.max_payload_length` |
| every number is a number, `surface_height` ≥ 0, ids are letters/digits/`_` | `... must be a number`, `... must be >= 0` |

Check it at once, without any simulator:

```bash
source scripts/env.sh
python3 -c "
from forklift_task_manager.mission_config import load_mission
m = load_mission('src/forklift_task_manager/config/warehouse_mission_mytest.yaml')
print(len(m.boxes), 'boxes OK')
for b in m.boxes:
    print(b.box_id, 'staging pickup', m.pickup_staging(b.box_id), 'staging dest', m.destination_staging(b.destination))
"
```

Look at the printed staging poses: they must lie on free floor inside the hall (section 6).

### Step 2: the load model (pallet + QR code)

Each box id needs a Gazebo model `qr_load_<id lower case>` with its QR code. A script makes
them from **all** mission files:

```bash
python3 src/forklift_simulation/scripts/generate_load_models.py
```

It writes `src/forklift_simulation/models/qr_load_box_d/...` (commit the new files; the test
`test_load_models` fails if they are not current). If you forget this step, the simulation
stops at the start with
`qr_load_box_d carries QR payload ... regenerate the load models` or `missing Gazebo model ...`.

### Step 3: the platform in the world

Open `src/forklift_simulation/worlds/warehouse.sdf` (or your own copy, section 5). The platforms
of the shelves are in the model `storage_platforms`. Add one `collision` and one `visual` (same
box, so that you see what the robot touches):

```xml
<collision name="shelf_04"><pose>6.0 5.3 0.125 0 0 0</pose><geometry><box><size>1.2 1.0 0.25</size></box></geometry></collision>
<visual name="shelf_04_v"><pose>6.0 5.3 0.125 0 0 0</pose><geometry><box><size>1.2 1.0 0.25</size></box></geometry>
  <material><ambient>0.1 0.25 0.6 1</ambient><diffuse>0.15 0.3 0.75 1</diffuse></material></visual>
```

* `pose x y` = the platform centre = **the x, y of the destination** (the platform is 1.0 m deep,
  the pallet is 0.8 m deep: the load stands 0.1 m behind the front face; `face_offset: 0.5` is
  half of the 1.0 m depth).
* `pose z` = `surface_height / 2` (0.125 for a 0.25 m deck); `size z` = `surface_height`.
* The width (x size) must be at least the pallet width 0.8 m; 1.2 m is the usual one.

The yellow floor marking of a pickup is only a picture (visual, no collision): add
`pick_04_marking` in the model with the other markings, same pattern as `pick_01_marking`.

### Step 4: the platform in the map

The robots localise with the map image. A platform that the image does not have is an unknown
obstacle for the planner, and the LiDAR matching gets worse. Two ways:

* **Draw it** (small change). The map is `resolution: 0.05` m per pixel, with the origin in
  `maps/warehouse.yaml` (`origin: [-8.023, -6.052, 0]` = the world position of the bottom-left
  pixel). Pixel from world: `col = (x - origin_x) / 0.05`, `row = (image height - 1) -
  (y - origin_y) / 0.05`. The SLAM style of a platform: the **outline occupied (value 0)**,
  the inside **unknown (205)**, the free floor 254. `scripts` or your own python script can do
  it; `src/forklift_simulation/scripts/make_open_world.py` (`make_map`) is a worked example:
  read it, copy it, change the rectangle. Do not draw by hand in an image program (the values and
  the PGM header must stay).
* **Map the world again** (cleaner, 3 minutes): section 5, step 2.

Check: the outline of each wall and platform front must be within 10 cm of its world position.
`docs/navigation.md` (section 1) says how this was checked.

### Step 5: start it

```bash
ros2 launch forklift_bringup multi_sim.launch.py mission:=mytest start_mission:=true
```

(`mission:=<name>` reads `warehouse_mission_<name>.yaml`.) For a repeated, judged run see
section 7.

## 3. Add a pickup/destination for a load that two forklifts carry

This needs a **joint load**: read `docs/two_robot_carry.md` first. In short, you add `joint_loads:`
to the mission file, the parts are normal boxes (one per forklift) at places that stand side by
side, and the platform and the pickup marking must be wide enough. The validation checks:

| Rule | Error text |
|---|---|
| the parts have the same yaw and stand in one row, evenly spaced | `part ... has another yaw`, `is not in one row`, `must be evenly spaced` |
| at least **1.1 m** between the parts (two forklifts are 0.98 m wide); the project uses 1.2 m | `at least 1.1 m apart` |
| a box is a part of one joint load only | `is part of another joint load` |

The platform of a 2.4 m load must be wider than the load plus the margins: the project uses
**2.8 m** (`make_open_world.py`, `PLATFORM_WIDTH`). Use `make_open_world.py` as the pattern for
a world change: it makes a new world and map from the old ones **by script** and has a test that
fails if the generated files are not current.

## 3b. Add a transfer station (a handover between two robots)

A **transfer station** is a marked place on the floor that is a pickup and a destination at the
same time. One robot puts a pallet there, another one picks it up. Use it when one robot can
reach a place that the other cannot (a high rack deck) and the way to the destination is long:
[handover_mission_plan.md](handover_mission_plan.md).

```yaml
transfers:                      # in the file of the hall (the big hall: make_big_world.py)
  TRANSFER_1: {x: -12.0, y: 3.0, yaw: -1.5708}      # yaw: the QR face, as every other place
boxes:                          # in your mission file
  - {id: BOX_R, destination: OUT_1, pickup: PICK_A1_HIGH, via: TRANSFER_1}
```

Rules that the validation checks: the id is new (not already a pickup or a destination), the
station is on the floor (`surface_height` 0 or absent), `via` names a station, and no load
*starts* at a station or has one as its final destination. Several boxes may share a station;
the coordinator then sends the next pallet only when the station is free again.

Where to put it: open floor, 3 m or more from the other places of its row, 1.7 m of free floor
around its staging pose (the test `test_each_staging_pose_has_room_to_turn` checks this), away
from the home poses of the robots, and not in the aisle in front of the rack that the other
robot has to use. Draw a floor marking for it in the world script, as for a dock lane, so that
the place is visible in Gazebo; the pallet itself must stay **out of the map** (it moves).

## 4. Change the number or the order of the boxes

Only the `boxes:` list of your mission file changes. One box = one pickup. The order of the list
is the order of the mission. The fleet coordinator gives the tasks to the robots; you do not set
which robot takes which box. More boxes than robots is normal (the robots take the next box when
they are free).

## 5. Make the hall bigger

A bigger hall is a **new world and a new map**, with a new name. The old ones stay (the tests use
them).

### Step 1: the world file

Copy `worlds/warehouse.sdf` to `worlds/warehouse_<name>.sdf` (for example `warehouse_big.sdf`).
Keep these things:

* `<world name="warehouse">`: **do not rename the world**. The simulator services have the path
  `/world/warehouse/...` and the code uses it.
* The model `floor` is a plane of **40 × 40 m**. A hall wider than about 38 m needs a bigger
  plane.
* The model `walls` has four boxes (`north`, `south`, `east`, `west`) that are the walls: the
  hall of the project is x ∈ [−8, 8], y ∈ [−6, 6]. Change their `pose` and `size` together
  (the wall centre is at `±(half length + 0.1)`, the thickness is 0.2 m).
* The robots start at their **home** poses (section 5, step 4); keep them inside the new hall.
* Move the platforms, markings and racks to the places of your mission.

### Step 2: the map

Mapping of the real new world is the clean way:

```bash
ros2 launch forklift_bringup sim.launch.py mode:=mapping spawn_loads:=false world:=<path of the sdf>
python3 scripts/build_map.py -o src/forklift_navigation/maps/warehouse_<name>
colcon build --packages-select forklift_navigation
```

Before that, edit `ROUTE` in `scripts/build_map.py` (a loop through the aisles of **your** hall:
the robot must see all walls and platforms) and keep `START = (-6, 0, 0)` equal to the first
robot's **home** pose (the script moves the map origin by this pose, so that the map frame
equals the world frame). Read `docs/navigation.md`, section 1.

The map is correct when the walls and platform fronts are within 10 cm of the world.

### Step 3: tell the launch file the name

`multi_sim.launch.py` takes `world:=<name>` and looks for `worlds/warehouse_<name>.sdf` and
`maps/warehouse_<name>.yaml` (the name `default` is `warehouse.sdf`). The world and the map must
both exist after `colcon build` (the build installs everything in `worlds/` and `maps/`).

```bash
colcon build --symlink-install --packages-select forklift_simulation forklift_navigation forklift_bringup
ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=mytest start_mission:=true
```

If a file is missing you get: `world:=big: ... does not exist` with the path that it tried.

### Step 4: the things that depend on the size of the hall

| Thing | Where | What to do |
|---|---|---|
| Home (parking) poses, also the spawn poses | `src/forklift_fleet/config/fleet.yaml` (`home.forklift_1`, `home.forklift_2`) | inside the hall, on free floor (the floor markings of the homes in the world are 2.8 × 1.4 m) |
| Walking area of the test person | nothing to do: `scripts/person_roamer.py` (the default) takes the free floor from the map of the world | only the old walker `--walker person_walker.py` needs `--walker-args "--ax -15 --bx 15"` (default: along y = 0.8 from x = −7) |
| Free places to pull over for another robot or a person | automatic from the map | the distance limit `pullover_max_distance: 14.0` m in `fleet.yaml` is enough for halls up to about 25 m |
| Waiting distance at home | `home_wait_radius: 8.0` m in `fleet.yaml` | grow it with the hall if the robots park too early |
| Zones around the places | automatic from the mission file (`zone_radius: 2.0` m) | none |
| Costmaps | the global costmap takes the size of the map image | none |

### Worked example: the big hall (`world:=big`)

`src/forklift_simulation/scripts/make_big_world.py` makes a warehouse of 30 x 32 m **by script**:
`worlds/warehouse_big.sdf`, `maps/warehouse_big.pgm/.yaml` and
`config/warehouse_mission_big.yaml` (all places of the hall). From the north to the south:

| Part | What | Places |
|---|---|---|
| E | wall rack (face to the south) along the whole wall; the wide middle bay (x = 0, 3.6 m between the posts) is for the joint load, lower deck | E1..E8, SHELF_BIG_W/E |
| aisle 2 | 6.5 m between the rack faces | |
| D / C | island rack 2: two racks back to back, 6 bays, middle gap 8.2 m | D1..D6, C1..C6 |
| aisle 1 | 6.5 m | |
| B / A | island rack 1: the same | B1..B6, A1..A6 |
| open floor | the homes of `fleet.yaml`, (-6, 0) and (5, 0) | |
| dock | floor lanes of the incoming pallets (west), the wide lane (x = 0), ramps of 0.25 m (east); doors and trucks (visual only) | IN_1..4, PICK_BIG_W/E, OUT_1..4 |

Each rack bay has two decks (`_LOW` 0.30 m, `_HIGH` 1.30 m: only the high-lift robot); the pickup
at a deck is `PICK_<name>`. The distances that the robots use are the ones of the normal hall
(the load 0.5 m behind the face, 3 m between the places of a row, 1.7 m of free floor around
each staging pose), so the robot code does not change. Two things are new and not yet tested in
a full run: **aisles with racks on both sides** (6.5 m; the staging poses of the two faces of an
aisle are 2.3 m apart), the joint load on a rack deck between posts (0.65 m from each post) and a
hall this large (longer missions).

```bash
python3 src/forklift_simulation/scripts/make_big_world.py          # after a change of the script
ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=big start_mission:=true
python3 scripts/regress.py --mission big --world big --runs 5 --timeout 900
```

| Mission | Boxes |
|---|---|
| `big` | 4 incoming pallets: dock lanes to the racks (C5_HIGH: high-lift robot only) |
| `big_out` | 4 outgoing pallets: rack decks to the ramps (B6_HIGH: high-lift robot only) |
| `big_carry` | the 2.4 m joint load: wide dock lane, through both middle gaps, to the middle bay of the wall rack (0.30 m) |

* The map is **drawn** from the shapes of the world (outlines occupied, inside unknown, as in the
  SLAM maps). To replace it with a scan: start the mapping bringup with the big world and run
  `scripts/build_map.py --world big -o src/forklift_navigation/maps/warehouse_big`. Then
  `make_big_world.py --check` fails, because the map is not the drawn one any more: remove the
  map from `build()` of the script if you keep the scan.
* **Stock.** About three quarters of the free rack decks hold a pallet with cartons, crates or
  wrapped goods (no QR labels), and 16 stacks stand on the floor at the side walls (they are
  obstacles in the map). The decks and floor lanes that any `warehouse_mission_big*.yaml` uses
  are kept free. The stock is the same at each run (`STOCK_SEED`, `STOCK_FILL` in the script).
  After you add a mission with a new place, run `make_big_world.py` again (the `--check` test
  fails until you do): the stock moves off that place.
* Do not edit `warehouse_mission_big.yaml`: change the script. The `big_out` and `big_carry`
  files are written by hand (only boxes).
* There are about 30 ceiling lights (for the QR labels on all rack faces). On a small GPU, use
  `gui:=false`.
* `test_big_world.py` (package `forklift_simulation`) checks without a simulator: a deck with the
  face and the height of the mission at each deck place, a marking at each floor pickup, the
  faces in the map, free floor at the floor pickups, 1.7 m of turning space at each staging pose
  and home, 3 m between the places of a row, the 8.2 m middle gaps and the 6.5 m aisles.

## 6. Where there must be free space (rules of thumb that the code uses)

These come from `fleet.yaml`, `nav2_params.yaml` and the robot size (the forks are 1.45 m long, a
forklift with its forks has a swing radius of about 1.45 m, the body is 0.98 m wide):

* **At each staging pose and before it**: a free circle of about **1.7 m** radius (`turn_clear`:
  below that a forklift cannot turn on the spot). Walls closer than that make the robot turn
  badly.
* **Aisles**: the pull-over logic keeps a waiting robot **3.2 m** from the path of another robot
  (`pullover_corridor`: two forklifts with forks pass). The project's aisles are about 8 m wide;
  narrower aisles are untested.
* **Places in a row**: the project uses 3.0 m between the centres (each place has a zone of
  radius `zone_radius: 2.0` m; the robots take turns in a zone). Closer places are untested: try them
  with `regress.py`. Two places whose zone centres are less than 0.5 m apart are **one** zone (this
  is how the decks of one rack work).
* **A pull-over spot** needs 1.8 m of free space around it (`pullover_clearance`). If the hall is
  full, the robots cannot step aside.
* **A platform**: depth 1.0 m, deck 0.25 m high, at least 0.8 m wide (1.2 m used), the front face
  at `face_offset` 0.5 m from the load pose. The camera finds the QR code and the LiDAR measures the
  front face of the platform before the forks go in.
* **Columns and other obstacles in the middle of the hall** are bad for a forklift that carries a
  load: it turns on the spot there. (The "open" world has no columns for this reason.)

## 7. Check your change

1. **Mission file** (no simulator, seconds):
   ```bash
   source scripts/env.sh
   colcon build --symlink-install
   colcon test --packages-select forklift_task_manager forklift_simulation --cmake-args -DFORKLIFT_SIM_TESTS=OFF
   colcon test-result --verbose
   ```
   `test_mission_config` validates the mission files, `test_load_models` fails if a model is
   missing or old, `test_open_world` fails if the generated open world is not current.
2. **One look in the simulator**: `ros2 launch forklift_bringup multi_sim.launch.py gui:=true
   mission:=mytest world:=big` (without `start_mission:=true` the robots wait; the pallets must
   stand in front of the yellow markings, the platforms at the blue boxes).
3. **A judged run, several times** (this is the real test; the first run of a new layout often
   shows a mistake):
   ```bash
   python3 scripts/regress.py --mission mytest --world big --runs 5
   ```
   It runs the mission with a walking person, reads the ground truth of every load at the end
   and prints a table: PASS means all boxes delivered, every load within 10 cm and 5° of its
   target, nobody touched. The files stay in `~/.ros/forklift_regress/<mission>_<time>/`
   (`launch.log` of each run is there). A run that fails shows the reason in the last column.
4. A table with **5 of 5 PASS** is the goal. Fewer: look at `run_NN/launch.log` of the failed
   run; search for `WARN` and `failed`.

## 8. What needs a review by the software team

Do not do these alone; the code has limits that are not in the yaml:

* A destination or pickup higher than **0.35 m** (the forks stay up during the camera check,
  the rack decks are the existing example: `docs/racks.md`).
* A load that is **not 0.8 × 0.8 m** (`load.pallet`, `load.box`, `load.mass`) or heavier than
  30 kg (75 kg shared by two robots): these are the loads that were tested.
* A joint load carried by other robots than forklift_1 and forklift_2 (the roles: forklift_1
  leads).
* A hall with narrow places (< 3.2 m aisles, < 1.7 m turning space near a place), or halls
  with obstacles in the middle.
* Changing a robot's `home` so that the home is not in front of free floor.
* Anything in the **coordinator** (`fleet.yaml`) other than the home poses and the distance
  limits of section 5.

## 9. Short list of the errors you may see

| Message | Cause | Fix |
|---|---|---|
| `qr_load_x carries QR payload ... regenerate the load models` | the box or its destination changed, the model is old | `generate_load_models.py` (step 2) |
| `missing Gazebo model ...` / the loads are not spawned | no model for the new box id | `generate_load_models.py` |
| `boxes[i]: unknown destination` / `unknown pickup` | a typo in the mission file | fix the id |
| `pickup PICK_x already holds another box` | two boxes at one pickup | one more pickup |
| `world:=x: ... does not exist` | the world or map file has another name | `warehouse_<name>.sdf` and `warehouse_<name>.yaml` |
| robots do not move, `not localized` | the map image does not fit the world, or a home pose is outside the map | map the world again; check `home` and the origin |
| `WRONG_LOCATION: platform face expected at ... m` (in `load_handler` log) | the platform front face is not where `face_offset` says (or the platform is missing) | measure the platform front face: `face_offset` = distance from the load pose to it, along the load +x axis |
| a load is placed 0.1–0.3 m off, or the camera check fails | the platform in the world is not at the destination `x, y` | move the platform or the destination |
