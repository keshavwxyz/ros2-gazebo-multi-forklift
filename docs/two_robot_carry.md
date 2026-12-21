# Two-robot carry: one big load, two forklifts

Status 2026-12-07: steps 1 to 5 are built and the mission `warehouse_mission_carry.yaml` runs to
the end in the open world, also with a person who walks through the hall (`MISSION_COMPLETE`). In
the runs below that delivered, the load lands on the wide platform within 10 cm and 5 degrees of
the target (0, 5.3, -90 deg), most of them within 5 cm. The sections below keep the plan; "What
was built" (at the end) tells what differs from it.

## What the user asked for

* A big load that **two forklifts carry at the same time**, side by side. About 2.5 times the size
  of the normal load (one pallet is 0.8 m wide); not heavy.
* **forklift_1 (differential, high lift) leads, forklift_2 (Mecanum) follows** and moves as the
  leader moves (the Mecanum drive can go in every direction); both go, lift and put down together.
* Do not change the existing world and map: a **second world** like the first, **without the
  columns** in the hall, with pickup and drop places that fit the big load.
* The two-robot carry is tested in that second world.

## Step 1: the open world (done)

`python3 src/forklift_simulation/scripts/make_open_world.py` makes, from the normal files:

| file | what is different from `warehouse.*` |
|---|---|
| `worlds/warehouse_open.sdf` | no `columns` model; platform SHELF_02 is 2.8 x 1.0 m (was 1.2 x 1.0); the yellow pickup marking PICK_02 is 2.8 x 1.2 m |
| `maps/warehouse_open.pgm/.yaml` | the two columns erased; the outline of SHELF_02 redrawn 2.8 m wide (937 pixels changed) |

The same script also makes `world:=columns` (see "Columns back" at the end). The world keeps the
name `warehouse`, so all topic and service names are the same. Start it with
`ros2 launch forklift_bringup multi_sim.launch.py world:=open` (`world:=default` is the old one).
`person_test.py --world open` runs the person test there. The launch argument `map` of
`robot.launch.py` carries the map to Nav2, to the fleet agents (person detection) and to the
coordinator (pull-over spots).

## Step 2: the big load (choice)

One rigid Gazebo model, 2.4 m wide (y) and 0.8 m deep (x): the two forklifts stand side by side,
their centres 1.2 m apart (the body is 0.98 m wide, 0.22 m between them). Each forklift lifts one
half like a normal pallet:

```
   y = -1.2        -0.6          0         +0.6        +1.2
     |  ---  ///  ---  ///  .  ///  ---  ///  ---  |      pallet: deck 2.4 x 0.8
         stringers at y = -0.95 -0.6 -0.25 | +0.25 +0.6 +0.95
         pockets (0.25 m clear) at y = -0.775 -0.425 | +0.425 +0.775  = two forks of forklift at y = -0.6 / +0.6
```

* Each half has its **own QR code** at its centre (y = -0.6 and +0.6): `BOX_M1:<destination>` and
  `BOX_M2:<destination>`. Each forklift runs the normal pickup and placement skill for "its" box
  with its camera. The two halves are two *boxes* of the mission that belong to one joint task.
* The mass is 75 kg (2.5 times 30 kg, 37.5 kg for each forklift, below the rated load of both).
* The pickup places are two poses 1.2 m apart (PICK_BIG_L, PICK_BIG_R) on the wide marking; the
  destinations two poses 1.2 m apart on the wide platform (SHELF_02).
* `load:` in the mission file is one global geometry (`mission_config.py`,
  `generate_load_models.py`). The big load needs its own geometry. In the built version the two
  halves are two boxes of the mission, and a `joint_loads` entry (`BIG_1`, parts, mass) tells the
  code that they are one body (the QR of the halves still follows the normal grammar).

## Step 3: joint task in the coordinator (choice)

A *joint task* has two parts (M1, M2) and must be done by two robots **at the same time**:

1. The allocator gives M1 to forklift_1 and M2 to forklift_2 together, or to nobody (the leader is
   the differential robot).
2. **Barrier before the pickup:** both robots drive to their staging poses (they are 1.2 m apart,
   side by side; the zone and priority rules do not apply between the two parts: they are one zone).
   When both are ready, the coordinator releases the pickup for both. The same barrier is used
   before the lift is raised, and before the fork-in and the retract.
3. A part that fails stops the other one (the load must not be dropped or dragged).

## Step 4: the synchronous drive (choice)

After the pickup the leader (forklift_1) navigates with Nav2 to its destination pose. The follower
does not use its own Nav2: a controller in `fleet_agent` of forklift_2 holds the **pose relative to the
leader** (1.2 m to the side, the same yaw) with the holonomic base, from the leader's pose (AMCL, 5 Hz)
and its velocity (odometry). The load is one rigid body: an error of the relative pose bends it, so
the controller limits the speed of the leader when the error is large (the leader waits for the
follower). Collision protection stays: the LiDAR and the collision monitor of each robot.

## Step 5: the synchronous placement and the test

Both robots place at the same time on the wide platform, release together (barrier), retract
straight, and go home. Test: `person_test`-style runs in the open world and a mission with the big
load; success = the load on the platform within the tolerances of a normal placement, no contact,
no tilt over 8 degrees during the carry.

## Open questions

* How large an error of the relative pose does the pallet tolerate before it slides on the forks
  (it is measured in step 4; the friction of the load model is 1.0 since 2026-12-13, of the forks 0.8).
* The two QR codes at 1.2 m: can the camera of each forklift see only its own code at the staging
  distance (0.8 m)? The second code is 1.2 m aside, outside the field of view (to be measured).
* Whether the high-lift and the low-lift robots lift to the same height (the Mecanum lift is 0.45 m,
  the big load goes to the floor shelf, 0.25 m, so both can).

## What was built (differences from the plan)

Start: `ros2 launch forklift_bringup multi_sim.launch.py world:=open mission:=carry`, or the
whole test with `python3 scripts/person_test.py --world open --mission carry`.

* **One rigid load** `qr_load_big_1`: pallet 0.8 x 2.4 m, cargo 0.6 x 2.2 x 0.5 m, 75 kg, one QR
  code per half (`BOX_M1`, `BOX_M2`). Pick places `PICK_BIG_W/E`, drop places `SHELF_BIG_W/E`; the
  load turns by 180 degrees on the way (BOX_M1: west half at the pickup, east half on the shelf).
* **Allocation:** `forklift_fleet` gives both halves together (`dispatch_joint`, `joint_leader:
  forklift_1` in `fleet.yaml`), or none. The partners are exempt from each other's zone, path and
  rear conflicts; a person stops or releases both (no pull-over while carrying).
* **Sync points without the coordinator:** topic `/fleet/joint_sync` (`joint_sync.py`):
  "ARRIVED|box|point" and "ABORT|box|reason". Gates in `load_handler` before every step of the
  pickup and the placement (staged, aligned, inserted, lifted / released), and `leader_staged`,
  `carry_ready` in `mission_node`. A failure of one part aborts the other (`ERROR_PARTNER_FAILED`).
* **Drives in step:** while the forks are in the pallet (insert, back_out, retract) each robot
  reports "PROGRESS|box|phase|metres to go" (10 Hz). The robot that is ahead of its partner by more
  than 3 cm slows down and stops at 12 cm (`slow_factor`). Without this, one robot backed out half a
  metre before the other, the load slid about 15 cm forward on the forks, the placement used the
  old position of the load on the forks, and the verification failed (0.18 to 0.26 m too deep).
* **The carry** (`joint_carry.py`, `mission_node.py`): the leader drives with Nav2 at 0.3 m/s (set
  with `FollowPath.desired_linear_vel`); the follower holds the pose `leader o offset` with
  feedforward (leader speed plus the turn about the load centre) and a P term, and says its
  error. The leader stops when the error is above 0.40 m and goes on below 0.15 m. The turn of the
  rigid load about its centre is a drive on an arc of radius 0.6 m (v = -w * side, 0.25 rad/s).
  After Nav2 has ended (its yaw tolerance is 8 degrees) the leader trims the heading of the whole
  load to 1 degree. Without this trim the two robots corrected their own headings one by one at
  the platform, which twisted the load on the forks and pushed it 16 cm deeper (run 17).
* **Person layer:** the area of a joint load is not a person (`load_circles` at the places,
  `carried_load_circles` while carrying). The fork pre-raise during navigation is skipped for joint
  destinations (it toppled the load once).

* **Rear safety:** the partner stands 1.1 to 1.2 m beside the robot, its edge at 0.62 to 0.70 m,
  inside the normal rear corridor (half-width 0.64 m). The mission node tells `rear_safety`
  (`rear_safety/joint`, transient local) when the robot has a joint box, and the corridor is then
  0.54 m wide (`joint_side_margin`). Before this, a retract stopped for 90 s ("0.00 m behind") and
  the mission failed.

Results (`person_test.py --world open --mission carry`, scratch runs 15 to 20): run 15 (walker
ghost): delivered 2/2, 222 s, load at (0.001, 5.327); run 18 (real walker): 242 s, (0.003, 5.285),
-89.7 deg; run 20 (real walker, 14 stops for a person): 268 s, (0.045, 5.297), -88.4 deg; the
person never was inside a forklift. Runs 16 and 17 failed before the heading trim and the narrow
corridor were added (rear blocked 90 s; placement 0.18 m too deep).

* **Footprint of the formation:** while a robot carries a joint load, `footprint_manager` (and the
  scan self-filter) use `joint_footprint`: the own robot, the whole 2.4 m load and a box for the
  partner (`navigation/joint_side`, +1 partner on the left, -1 right, published by the mission
  node; the side does not change when the load turns, it is a rigid body). Nav2 (local costmap,
  collision monitor) checks the whole formation against obstacles, and the partner and the load
  are no obstacles for the LiDAR filters. The global planner of a normal drive (SmacPlanner2D)
  cannot check a footprint, so the leader switches to the planner `Formation` during the carry
  (see "Footprint-aware global planner" below). The local controller also checks the swept
  footprint of the whole formation (use_collision_detection).
* **Joint retry:** when one part of the load fails before the lift (alignment, QR, navigation),
  the other one gets PARTNER_FAILED, which is a retryable code for the pickup, the placement and
  the navigation, so both try again (the retry counts of `mission_manager.yaml` apply). An abort
  message carries the time of the failure; a robot that starts a new try ignores the older ones
  (`SyncBoard.restart`), and a robot that waits at a later sync point counts as having passed the
  earlier ones (`ORDER`), otherwise a late retry waited for a message that was not repeated.
  Test: `FORKLIFT_TEST_FAIL_FIRST_PICKUP=BOX_M1 python3 scripts/person_test.py --world open
  --mission carry` makes the first pickup of BOX_M1 fail (test hook in `load_handler`; off by
  default). Run 33: both retried, delivered 2/2, load at (-0.034, 5.373).
* **After the release** (`mission_node.separate`): the follower strafes 1.2 m away from the leader
  and the leader waits for it (sync point `separated`). Before this both stood 1.2 m apart on the
  side of the other one's home: the differential leader could not turn (rear swing zone) or
  reverse, and the pair blocked each other for minutes (and touched). In run 25 the gap grows
  from 1.2 to 2.7 m, the leader turns and both drive home without a conflict.
* **The placement `align` drive** also goes in step (run 24: the robots were 0.26 m apart during
  it and the load slid 10 cm forward on the forks).

* **Turns on the spot beside the partner:** the partner (edge at 0.62 m) was inside the rear swing
  zone, so the leader's heading corrections at the pickup did nothing (3 failed attempts, run 27).
  With a joint box `rear_safety` ignores points more than 0.58 m aside in the swing check
  (`joint_swing_ignore_beyond_y`); a person behind the robot still blocks the turn.

Runs with a real walker, 2026-12-06: 25: 216 s, load at (0.049, 5.271), -90.5 deg; 26: 196 s,
(0.020, 5.297), -93.1 deg; 28: 214 s, (0.019, 5.317), -90.2 deg; 29: 249 s, (0.033, 5.312),
-90.4 deg; 30: 243 s, (0.010, 5.310), -90.5 deg; 31: 183 s, (0.050, 5.319), -90.7 deg (the target
is (0, 5.3, -90 deg)). Run 27 failed (the heading correction above, and the simulator froze for
about 6 minutes).

Joint retry of the placement: `FORKLIFT_TEST_FAIL_FIRST_PLACE=BOX_M1` makes the first placement
of BOX_M1 fail (same hook, step PLACE). Run 35: forklift_1 failed, forklift_2 stopped with
PARTNER_FAILED, both retried, delivered 2/2 in 203 s, load at (0.015, 5.323), -91.2 deg, no FAULT.
(A forklift goes to FAULT only if the mission fails for good while it still holds a load; that is
meant, the retries come first.)

Runs 36 to 40 without the test hook: 36, 38, 39, 40 delivered 2/2 (196 to 230 s, load within
5 cm / 2.2 deg of (0, 5.3, -90 deg)). Run 37 delivered 1/2: after a good placement (load 3 cm
from the target) forklift_1's camera did not get 5 detections of its QR code in 8 s
(`PLACEMENT_NOT_VERIFIED`, `BOX_NOT_VISIBLE`), so its mission failed. The cause was not found
(the log only had the counters of detections). Now the verification tries a second 8 s window
before it fails, and the counters also show which box id was chosen (`chosen:<id>`), so the next
case can be told apart. Runs 39 and 40 passed without needing the second window.

Follower tracking error (`/fleet/joint_error`, run 41, 785 samples in the carry phase): mean
3.1 cm, 95th percentile 11.7 cm, maximum 18.7 cm. The peaks (4 of them above 15 cm) are at the
start or end of a leader move and fall back within about a second. In the longest stop of the
leader (about 5 s) the error stayed below 2.1 cm. The load stayed rigid in all runs.

Joint retry of the carry (Nav2 goal of forklift_1 cancelled 20 s after the carry starts, with
`ros2 service call /forklift_1/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"`;
runs 43 to 45). Run 43 found two faults in `follow_carry`: the follower saw the old `abort` flag of
the leader and used up its retries in 3 s, and after a failure it did not announce `carry_ready`
again, so the leader waited for it until the timeout. Now the follower waits for the leader to start
again (`retry_wait` 20 s) and announces on every try. Run 44 then showed that the follower must not
measure its place again in a retry: after the failure the robots stood up to 0.47 m off the nominal
x offset (the load slides on the forks), a new measure took that as normal, and the placement was
0.19 to 0.29 m too deep. Now the place of the first try is kept until the success or a new pickup.
Run 45: both retried, delivered 2/2 in 245 s, load at (0.036, 5.308), -90.7 deg, placed 7 cm from
the target.

Camera check of the placement by the partner. In runs 37 and 48 a good placement (load within a
few cm) failed the mission: the camera of forklift_1 did not see its own QR code (once "not
seen", once "the load ahead is BOX_M2", the code of the other half). The mission then failed with
the robot standing still, and the test person stood next to it for 67 to 73 s (the "touching"
numbers of those runs; the robot could not move away). The load is rigid, so now a robot whose own
camera check fails accepts the placement if the partner confirmed its part (sync point `verified`,
`verify_partner_wait` 10 s). A placement that is seen but off the target still fails. Test:
`FORKLIFT_TEST_FAIL_FIRST_VERIFY=BOX_M1` (run 49: forklift_1 failed its own check, the partner
confirmed, 2/2 in 141 s, load at (0.027, 5.315), -89.7 deg). Runs 50 and 51 without a hook:
2/2 in 170 and 190 s.

Person layer: memory of a person who stood still. The run 42 case (the forklift crept towards a
person who stood still, after the person went out of its view while it reversed) is reduced if a
person who stood still is remembered after the robots lose sight of them
(`HumanTracker(stand_memory)`, `human_stand_memory` 15 s in fleet.yaml; forgotten as soon as a
robot looks at the place, 1 to 4.5 m ahead within 50 degrees, and sees nobody). For all robots
this made the carry slow (run 46: 320 s instead of about 110 s, stops of 25 to 30 s for a person
who had gone). So the memory counts only for a robot without a mission (it goes home or pulls
over, `mission_running` false); a robot on a mission waits only for the people that it sees.
Runs 52 to 55 with this: 2/2 in 201 to 243 s, the person never nearer than 0.35 m to a forklift
outline, load within 5 cm / 2 deg. Four runs do not prove that the case is gone (it was seen in
2 of about 16 runs before).

Footprint-aware global planner. During the carry the two robots are one body (about 2.4 m by
1.5 m, circumscribed radius 2.36 m). The mission manager of the leader switches the global planner
of Nav2 at run time (topic `planner_selector`) to `Formation` (SmacPlannerHybrid, Dubin, minimum
turning radius 1.2 m) and the inflation radius to 2.5 m (`carry_planner`, `carry_inflation`), and
back to `GridBased` after the carry (`normal_*`). The global costmap uses a `footprint` polygon
(not `robot_radius`), which the footprint manager updates (`global_costmap/footprint`), so the plan
checks the real outline. With a smaller inflation radius than the circumscribed radius the planner
logs an error at each plan, hence 2.5 m. Result: 5 of 5 missions delivered in the runs reg2 and
reg3. A layout with a narrow gap, where it should matter, was not tried.

Regression check. `scripts/regress.py` runs a mission many times (fleet mission, a walking person,
ground-truth recorder of the loads) and judges each run: MISSION_COMPLETE with all boxes delivered,
each load within 10 cm / 5 deg of its target, the person never within 0.25 m of a forklift outline
(rules in `forklift_test/regression.py`, test `test_regression.py`). Options `--hook STEP=BOX` and
`--cancel-nav` inject the faults of this document. How to use it for a new map:
`docs/adding_places_and_maps.md`.

Partner QR. In run 2 of the regression reg4 the pickup check of forklift_2 saw the QR code of
BOX_M1 (the other half of the load, 2.4 m away), reported IDENTITY_MISMATCH, which is not
retryable, and the mission failed. A QR code of a part of the same joint load now counts as "not
visible" (retryable, the message names the other half).

Person next to the load (reg4 run 1). A person who stood still next to the formation was lost
from the view of the sensors when the robots came near. The track ended after 1.5 s, the guard
said "the person went away", the carry continued and the person was in contact for 80 s. Now a
robot on a mission also keeps a remembered person who stands within `human_close_memory` (3 m) of
the robot or its path (fleet.yaml; a far remembered person does not count, which kept the carry
slow in run 46). Regression runs: reg4 (before) 3 of 6 pass; reg5 (with this and the partner QR
fix) 5 of 6 pass (149 to 236 s, load error at most 3.6 cm / 1.7 deg); the failing run had a
person at 0.21 m from an outline for 2.6 s, no run had the long contact or an identity failure.

Localization during the carry. `scripts/loc_error.py` records the distance of the estimated pose
(TF map -> base_footprint: EKF + AMCL) to the ground truth at 5 Hz (evaluation only). One run of
the carry mission (209 s, 2/2 delivered), by phase:

| Phase | Robot | Position error median / 95% / max | Heading median / 95% / max |
|---|---|---|---|
| to the pickup | forklift_1 | 1.7 / 5.9 / 11.3 cm | 0.44 / 1.2 / 1.9 deg |
| to the pickup | forklift_2 | 0.8 / 8.2 / 11.3 cm | 0.26 / 0.6 / 1.1 deg |
| joint carry | forklift_1 | 3.8 / 5.3 / 8.8 cm | 0.48 / 0.8 / 1.3 deg |
| joint carry | forklift_2 | 2.7 / 5.8 / 6.4 cm | 0.19 / 0.7 / 1.2 deg |
| placement and end | forklift_1 | 2.8 / 8.5 / 11.2 cm | 0.44 / 1.1 / 1.6 deg |
| placement and end | forklift_2 | 3.0 / 9.0 / 11.2 cm | 0.44 / 1.4 / 4.0 deg |

So the load with its 2.4 m width does not make the estimate worse than a single robot's (median
3 to 4 cm, as in the single-robot runs). Over the whole run the largest error was 29 cm / 7 deg
(forklift_2, outside these phases). One run only: it shows the order of magnitude, not a
distribution.

Columns back (world:=columns). The normal hall has two columns at x = -1.5 and 1.5, right on the
straight way from PICK_02 to SHELF_02. The clear gap between them is 2.7 m, the formation of the
two forklifts and the load is about 2.5 m wide (`joint_footprint`: far side 1.87 m, near side
0.65 m): 9 cm on each side, the same size as the localization error (up to 9 cm) and the
tracking error of the follower (20 to 30 cm in the turns), so the formation cannot pass between
them. The planner agreed: with the columns at +-1.5 both runs failed, "Formation plugin failed to
plan ... no valid path found" (the Dubin planner has no reverse, so after the pickup it cannot
shift 2.3 m sideways in the 2 m before the columns). Fix without a new motion model: the columns
of `world:=columns` stand at x = +-2.5 (gap 4.7 m, 1.1 m on each side). Both runs in that world:
2/2 delivered in 252 and 156 s, load within 2.1 cm / 0.8 deg, no person contact. It is made by
`make_open_world.py` like the open world (the columns are moved in the world and in the map).
Run: `python3 scripts/regress.py --mission carry --world columns --runs 5`.

Open points: after a failed placement forklift_2 once went to FAULT (that happens only when the
mission fails for good with a load on the forks; the joint retry now comes first, run 35); the
cause of the missed QR check in run 37 is not known; the same big load has not been tried in the
old world (it does not fit the 1.2 m platforms).
