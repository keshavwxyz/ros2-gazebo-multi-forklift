# Testing

```bash
source scripts/env.sh
colcon build --symlink-install
colcon test && colcon test-result --verbose          # all tiers (about 30 min with Gazebo)
# skip the Gazebo tests (CI): build with the option, then run `colcon test` as above
colcon build --symlink-install --cmake-args -DFORKLIFT_SIM_TESTS=OFF
# one Gazebo test, with its own ROS domain and Gazebo partition:
cd build/forklift_test && ctest -R test_sim_mission --output-on-failure
```

Each Gazebo test operates in its own ROS domain (111–122) and Gazebo partition. Thus a test
does not see the data of a different simulation. launch_testing writes subtest failures only
to the raw log (`build/<pkg>/Testing/Temporary/LastTest_*.log`; search for `^FAIL:`). It does
not always write them to the XML.

## Tiers

| Tier | Content | Location | Necessary items |
|---|---|---|---|
| 1 Unit | pure logic: kinematics, lift profiles, load-handling geometry, QR codec / detection / pose, mission configuration, **mission state machine** (24), navigation configuration, simulator assets | `test/` of each package | none |
| 1 Lint | flake8, pep257, xmllint, lint_cmake | all packages | none |
| 1 Guard | `test_no_simulator_shortcuts`: the autonomy code must not use simulator ground truth, entity names, teleport or attach | `forklift_test` | none |
| 2 Integration | mock ros2_control (drive, lift, e-stop), EKF with lagged odometry, QR node on synthetic images, **mission manager node** without servers | `forklift_test`, packages | only ROS |
| 3 Simulation | sensors and TF, motion, perception, navigation, pickup/place, **full mission**, rear safety, **two-forklift fleet and conflicts** | `forklift_test/test/test_sim_*.py` | Gazebo + GPU |
| 3 Regression | `scripts/regress.py`: one command runs a mission N times in Gazebo with a walking person and judges each run (delivered, load within 10 cm / 5 deg, no contact); `--hook` and `--cancel-nav` inject faults. See `two_robot_carry.md` and `adding_places_and_maps.md` | `scripts/`, `forklift_test/regression.py` (unit test `test_regression.py`) | Gazebo + GPU |

## The pallet handover (2026-12-20, unit tests only)

The two legs of a handover are covered by unit tests (tier 1): `forklift_fleet/test_registry.py`
(the second leg waits, a failed or held first leg stops it, a box is delivered when its last leg
is), `forklift_fleet/test_handover_allocation.py` (only the high-lift robot can take the first
leg; the fast robot gets the second one; the planner expects 300 s against 356 s for the solo
baseline, with the old speeds of `fleet.yaml`), `forklift_task_manager/test_mission_config.py`
(`transfers:`, `via:`, the legs, the QR label of both legs) and
`forklift_simulation/test_big_world.py` (the stations are free floor with room to turn, 3 m
apart, with a marking).

**Not run in Gazebo yet.** The two steps that are open:

```bash
python3 scripts/regress.py --mission big_handover      --world big --runs 5 --people 0
python3 scripts/regress.py --mission big_handover_solo --world big --runs 5 --people 0
```

Then the same with `--people 3`, and the medians of the two missions compared (the acceptance
rules are in [handover_mission_plan.md](handover_mission_plan.md), section 6). Watch the first
run for: the placement on the floor (no platform face, so the error is the localization error),
the pickup of a pallet that stands at a station, and whether a waiting pallet is pushed.

## Unit tests on 2026-12-06

Each package run alone with `python3 -m pytest` in its directory (unit, lint and guard tests, no
simulator): `forklift_description` 94, `forklift_perception` 42, `forklift_simulation` 41,
`forklift_task_manager` 119, `forklift_control` 97, `forklift_fleet` 107, `forklift_navigation`
73, `forklift_localization` 1, and the quick tests of `forklift_test` (regression rules,
experiments, guard) 26: all pass. The Gazebo tests (`test_sim_*`) were not run again in this
version; the joint carry is checked with `scripts/regress.py` instead (see `two_robot_carry.md`).
The results below are from the multi-forklift version of 2026-10-29.

## Regression runs on 2026-12-17 and 2026-12-18 (speeds, depth correction, big hall)

`scripts/regress.py` (headless, small hall and big hall, `--people 3` roaming test persons
unless a row says no people). The Gazebo test files (`test_sim_*`) were **not** run again.

| Check | Result | Notes |
|---|---|---|
| `carry`, speed 1.0 / 1.3 m/s, no people | 1 of 6 | forklift_1 stops 10 cm / 4 deg off its staging pose: `BOX_NOT_VISIBLE` |
| `carry`, old speeds 0.8 / 1.0 m/s, no people | 10 of 10 | 135 to 145 s |
| `carry`, 80 % limit for joint loads, no people | 6 of 6 | 151 to 166 s |
| `carry`, 80 % limit, 3 people | 17 of 20 (5/6, 7/8, 5/6) | failures: a 14.8 cm placement shift once; a test person boxed in for 460 s once (test tool, solved); the leader at a wrong staging pose once |
| `racks`, 3 people | 5 of 6 (two series) | the failure was a test person boxed in a wall pocket for 500 s (test tool; the roamer now squeezes past) |
| `big_out`, full new speed, 3 people | 2 of 4 | ramp error 11.6 cm (AMCL bias, see below); one load fell from the forks during a 440 s drive |
| `big_out`, old speed | 1 of 1 | 444 s, against 232 to 266 s at the new speed (not repeated) |
| `big_out`, new speed + 80 % limit while carrying, 3 people | 3 of 4 | 249 to 292 s, errors 5.4 to 6.8 cm; the failed run never started (Nav2 `bt_navigator` did not activate: see the table of failures) |

* **Per-box mass (`mission:=heavy`, 2026-12-21).** BOX_C weighs 200 kg in the mission file; the
  allocator gives it only to the high-lift robot (limit 500 kg; the Mecanum robot has 150 kg).
  The box is really 200 kg in Gazebo: a box with its own mass has its own model
  (`qr_load_box_c_200kg`), and the lift check expects the mass of the box, not `load.mass`. The
  other missions keep the 30 kg models. Gazebo, small hall, no people: `heavy` 1 of 1 (155 s,
  8.9 cm; the lift measured 200.0 kg), `default` 1 of 1 (119 s, 7.2 cm). With BOX_C at `PICK_03`
  (east) the two robots had to cross and stopped each other for 1000 s in 2 of 2 runs, so BOX_C
  is now at `PICK_01`, next to the home of `forklift_1`. The deadlock itself (a swap that
  does not resolve) is a weakness of the coordinator that was not studied.
* **Handover.** See [handover_mission_plan.md](handover_mission_plan.md): on the rack 2 of 3, on
  the floor 1 of 3, solo 1 of 1 (no people).

Decision: new speeds, with an 80 % limit for joint loads and while a load is carried
([navigation.md](navigation.md)). Only a few runs for each row: the numbers show the direction,
not a failure rate.

Other results of the same days:

* **Ramp placement error (big hall).** Ground truth minus AMCL is about +5 to +6 cm in x at the
  dock ramps for both robots (+6 cm in y for forklift_1), so the camera measures the box in the
  same wrong frame (6 to 11.9 cm against the 10 cm limit). `sigma_hit` 0.1 did not help. The
  insertion depth is now corrected with the LiDAR range to the platform face
  (`face_depth_correction`, limit 0.10 m, not for joint loads, where it pushed the rigid load:
  0.16 m error). `big_out` with it: 4 of 4, at most 8.3 cm. The lateral error is not corrected.
* **Unit tests:** `forklift_control` 40 tests of `test_load_handling_logic.py`, `forklift_navigation`
  `test_lifecycle_starter.py` 6; flake8 and pep257 of the changed packages are clean.

## Full suite on 2026-12-07 (after the joint-carry work)

`colcon test` of `forklift_test` with the Gazebo tests: 21 test files in about 30 min, **714 tests,
20 files pass**. All Gazebo tests pass except `test_sim_fleet_conflicts` (found two problems, see
below; the second one is solved and the test passes 6 of 6 runs after the change):

* **Body overlap (solved in the test).** The test outline of a robot was a box of |y| <= 0.61 m over
  the whole length. The chassis is 0.64 m wide, so a robot that passed 5 to 12 cm from the other one
  was reported as touching (3 of 4 runs). The outline now comes from the model (chassis, wheels,
  mast, fork tines). After that: 0 overlap samples in 4 of 4 runs.
* **Head-on at the east end of the hall (solved).** In 1 of 4 runs the mission ended after 90 s
  and forklift_1 was not at home. forklift_1 gave way and stood at the edge of the home zone of
  forklift_2: its tail covered the target pose of forklift_2, but it was not on the path and not in
  the zone, so nothing moved it (a cyclic wait of 34 s). The coordinator now sends a robot that
  gives way out of the destination zone of the other robot (`clear_destination`, with
  `body_reach` 1.4 m). After the change: 6 of 6 runs pass, 5 of them in 23 s and one with a pull
  over in 41 s.
* **Crashes while the simulation stops (solved or shown as a warning).** Four kinds in 10 runs
  of the conflict test, all after the test body had passed:
  `mission_manager` and `lifecycle_starter` ended with exit code 1 (rclpy could not convert a
  message while the launch stopped the node: a `TypeError` of the action-client feedback, a
  `RuntimeError` in `lifecycle_starter`; both nodes now drop that message and go on, as the other
  nodes did before for `RuntimeError`); `parameter_bridge` had a segmentation fault 20 ms after
  its SIGINT (code of `ros_gz_bridge`; the shutdown check prints a warning and accepts it, as for
  the known Nav2 and Gazebo cases); `gazebo` was killed (known, see
  [gazebo_setup.md](gazebo_setup.md)). After the change, the fleet, conflict and mission tests
  pass.

## Values of the full run of 2026-12-07

The measured values of the full suite above (one run, ground truth only for the measurement):

| Test | Result | Main values |
|---|---|---|
| Unit + lint + guard (all packages) | PASS | 776 tests with the mock tests, 0 failures |
| `test_fleet_coordinator` (7 fake-robot scenarios) | PASS | claims, robot loss, ack timeout, zones, path yield, deadlock, rear-blocked |
| `test_sim_sensors_tf` | PASS | rates, frame ids and TF of the front and the rear LiDAR |
| `test_sim_perception` (5) | PASS | 29 to 30 detections for each box, position error median 1 to 5 mm, yaw error median 0.3 to 1.1° |
| `test_sim_navigation` (8) | PASS | localization median 4.3 cm / maximum 10.5 cm, yaw maximum 1.25° (481 samples); staging errors 2.0 to 8.9 cm |
| `test_sim_pickup_place` (12) | PASS | transport drift ≤ 1.7 cm; placed 2.7 cm from SHELF_01 (ground truth) |
| `test_sim_rear_safety` (6) | PASS | rear scan 10.0 Hz, 181 rays; reverse stopped with a 0.43 m gap (STOP 0.35 m) |
| `test_sim_mission` (5) | PASS | 3/3: 4.6 / 3.4 / 1.6 cm from the target |
| `test_sim_fleet` (5) | PASS | 2 robots, 3/3 in 116 s sim; 1.2 / 4.9 / 1.9 cm; 0 overlap |
| `test_sim_fleet_conflicts` (3) | PASS after the changes above | rear-to-rear gap 0.34 m, the two robots STOP; head-on test: the two robots at home, 0 overlap (6 of 6 runs) |

The older values (2026-10-29, the first multi-forklift version with two standard robots; 489
tests) are in the history of this file. The pages of the design (`navigation.md`, `mission.md`,
`load_handling.md`) keep the measurements of their time and say so.

The Gazebo tests use the ROS domains 111–122. The ground-truth overlap check of the fleet tests
includes the body, the rear LiDAR housing and the fork tines.

## Failures found and solved in the multi-forklift version

| Symptom | Cause | Solution |
|---|---|---|
| lift locked at 0.000 m (4/4) after the rear LiDAR link was added | unknown Gazebo interaction; bisection found the link | spawn at 0.02 m, lift_controller lifts the forks at startup |
| INSERTION_BLOCKED at placement | the mast stopped ~1 cm from the platform face | the insertion stops at the face that the LiDAR measures (4 cm margin) |
| the rear LiDAR housing was outside the Nav2 footprint | rear edge of the footprint −1.18 m, the housing goes to −1.23 m | footprint −1.25 m, rear safety measured from −1.23 m |
| robot never available / QR topic missed / AMCL never published map→odom | DDS discovery misses at intervals (~70 nodes) | watchdogs subscribe again, CHECK_SYSTEMS subscribes again, lifecycle_starter cycles AMCL |
| 3 navigation retries in 0.2 s against an old map→odom | no delay between the retries | 2 s retry_delay |
| the robot in the conflict test could not turn | test pose 1.3 m from a column (fork swing 1.44 m) | the test geometry is moved |
| head-on livelock (> 10 min) and possible fork-to-fork contact | the robot that gave way waited in the home zone of the other robot; the LiDAR cannot see the tines; "carrying" came from a sensor value that changed quickly | zone-clearing priority rule, peer outlines in the costmaps, "carrying" from the task state |
| a failed navigation to home was not tried again | the coordinator ignored the result, "home" = in 0.6 m | 0.25 m tolerance, 3 retries |

## Failures found and solved in the single-forklift mission

| Symptom | Cause | Solution | Evidence |
|---|---|---|---|
| `place` immediately after `pickup` put the box 1.26 m from the target | the docking controller moved 4.7 m (no planning) | the skills first move to the staging pose with Nav2; 3 m docking limit | same request: 3.8 cm |
| 2nd box: `LIFT_FAILED` | in Gazebo, a lift on its lower hard stop gets stuck when the robot moves | park at the insertion height | occurred 2/2; 0/2 when parked at 0.02 m |
| the bringup stopped, the test did not start | `planner_server` had a segfault in configure (in Nav2) | respawn the Nav2 servers, lifecycle_starter monitors them | SIGSEGV sent: recovered 3/3, then navigation was successful |
| (big hall, `big_out`) the mission never started, 1500 s | the starter read `controller_server: active` 3 s after the start, but that node was never configured; `bt_navigator` then repeated "Action server follow_path not available" every 10 s | ACTIVE only after two reads in a row; after `stall_timeout` the nodes before the stalled one are examined again (`lifecycle_starter.py`) | once in the big-hall runs of 2026-12-18. After the change: 3 normal launches; not measured over a long series |
| BOX_B placed 10.7 cm from the target (limit 10) | variation: AMCL (≤ 8 cm) + insertion depth (≤ 6 cm) | **not fully solved**, refer to the open problems | next two runs: ≤ 3.7 cm |
| pickup accepted with a load on the forks | no guard | `INVALID_REQUEST` | test_8 |
| test_7 thought that the robot points to an incorrect box | not correct after the navigate-first change | new test: remote pickup | test_7 |

## Not done / not covered

* **Never occurred in the simulation.** The code paths have timeouts and safe stops, and unit
  tests check the response of the mission: `INSERTION_BLOCKED`, `PICKUP_NOT_VERIFIED`,
  `WRONG_LOCATION`, `IDENTITY_MISMATCH` at a correct pickup, `ALIGNMENT_FAILED` after all the
  retries, skill cancel during operation, emergency stop *during* a mission (mock and Gazebo
  tests check the twist_mux e-stop, but only unit tests check the e-stop response of the
  mission), mission cancel in Gazebo, AMCL crash.
* **Repeatability:** after the lift solution, the full mission delivered 3/3 boxes and went
  back to home in all 3 Gazebo runs (one manual run, two suite runs). The mission *test* passed
  in 2 of them. The third run failed its 10 cm placement limit (10.7 cm). The run before the
  lift solution failed (`LIFT_FAILED` on the second box). There are no long-run statistics and
  no random start poses.
* **Multi-forklift, not done in Gazebo:** a robot that reverses into a
  different robot during a mission (the REAR_BLOCKED coordination path; only fake robots and the
  rear-to-rear Gazebo test of the safety layer cover it); robot loss, ack timeouts and deadlock
  recovery (only fake robots); HELD task recovery.
* **Multi-forklift repeatability:** the two-robot mission completed 3/3 in the last 4 runs
  (three test runs, one manual run). Previous development runs failed for the causes in the
  table above.

## Open problems

1. **Placement accuracy: 0.5–10.7 cm in 19 placements, measured against ground truth**
   (small hall, 2026-12; in the big hall the ramps add an AMCL bias of +5 to +6 cm, see the
   results of 2026-12-18; the insertion depth is now corrected with the LiDAR)
   (median ≈ 3 cm; one is more than the 10 cm limit of the mission test). The causes are AMCL
   (3–8 cm at the shelves) and the insertion depth (ground truth 0.80–0.86 m on the forks). The
   estimate of the robot for the load on the forks is nominal, because it comes from the
   odometry of the commanded motion. A fiducial on each platform, or a contact sensor on the
   fork backrest, can remove most of this error. The ±20 cm margin of the platform holds the
   load safely in all the observed cases.
2. **Nav2 `planner_server` segfault** (1 in ~40 launches, cause not known). Now the system
   recovers automatically, and the test output shows a WARNING.
3. **Gazebo shutdown stop** (SIGKILL necessary, at intervals); the test output shows a
   WARNING. One time, `parameter_bridge` had a segfault (−11) at shutdown after a mission test
   that passed.
4. **Two-robot graph:** DDS discovery misses and rclpy take errors at intervals; decreased, but
   the cause is not known (refer to [multi_robot_coordination.md](multi_robot_coordination.md)).
5. **Home parking:** 3–8 cm / ~2.5° from home (ground truth). AMCL in the home area, which has
   few features, and the 8 cm / 3.4° goal tolerance limit the accuracy.
6. **Open since 2026-12-18:** the list of known problems and missing features is in
   [PROJECT_PLAN.md](PROJECT_PLAN.md) (section 7a), the next mission in
   [handover_mission_plan.md](handover_mission_plan.md).
