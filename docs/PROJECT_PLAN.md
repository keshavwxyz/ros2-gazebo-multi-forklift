# Project Plan: Cooperative Multi-Robot Warehouse Logistics

ME 48B course project (Boğaziçi University), team of four. This file is the shared reference for the
goals, the current status, the architecture direction and the to-do list. Update it in the same
Pull Request as the work it describes.

**Legend for status**

| Mark | Meaning |
|---|---|
| ✅ **Verified** | We ran it on our own machine and saw the result. |
| 🗓 **Planned** | Not done or not tried yet. |

Do not move an item to ✅ until a team member has run it. A README claim is not a test.

## Status in one view (2026-12-18)

| Scenario | State | Where |
|---|---|---|
| A: individual transport | Done. Allocation by capability (mass, lift height) and time; two robot types; racks with two levels. | `multi_robot_coordination.md`, `racks.md` |
| B: pallet handover | **Not done.** There is no transfer station. | |
| C: cooperative oversized load | Done in simulation: both forklifts carry one 2.4 m, 75 kg load (`world:=open mission:=carry`), with retries; without people 6 of 6 regression runs pass, with 3 roaming people 17 of 20 (80 % Nav2 speed limit for joint loads). | `two_robot_carry.md` |
| D: dynamic obstacles | Done for walking test persons (block figures that the LiDAR senses): the robots stop, pull over and continue; regression runs use 3 roaming persons. | `multi_robot_coordination.md` |
| Tools for the next group | A how-to for new places and a bigger hall; a regression check with one command (`scripts/regress.py`). | `adding_places_and_maps.md`, `testing.md` |

The phase lists in section 7 are the history of the plan. The boxes that stay open are listed
again in section 7a.

---

## 1. Goal

Simulate a warehouse where two autonomous forklifts with **different capabilities** cooperate
to move pallets and other loads. A central task manager assigns work using the capabilities of
each robot and the properties of each load.

Stack: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox, robot_localization,
ros2_control, gz_ros2_control. Reuse existing software wherever possible.

Base repository: `keshavwxyz/ros2-gazebo-multi-forklift` (Apache-2.0). Our fork:
`borgakk/ros2-collaborative-forklift` (the `origin` remote of this workspace).

## 2. Scenarios

| | Scenario | Summary | Depends on |
|---|---|---|---|
| A | Individual transport | The task manager gives a load to a suitable forklift (weight, size, location, destination, shelf height). A light pallet on a low shelf goes to the fast robot. A heavy pallet or a high shelf needs the high-lift robot. The slow robot can also do long trips. | capability model, scheduler |
| B | Pallet handover | The high-lift robot takes a pallet from a high rack to a **transfer station**. The fast robot picks it up and delivers it. The manager decides if the handover is worth it (distances, availability, completion time). Sequence: place, release, pick up, verify. | A, transfer stations |
| C | Cooperative oversized load | Both forklifts carry one long object at the same time (front-back support). Their motion is synchronized to avoid rotation, oscillation and instability. | robot models, load attachment, cooperative controller |
| D | Dynamic obstacles | Walking workers (Gazebo Actors). The forklifts detect them, slow down, stop or replan. | warehouse, sensors |

## 3. Target robots

| | Robot 1: high-capacity | Robot 2: fast |
|---|---|---|
| Drive | Differential | 4-wheel Mecanum (lateral motion) |
| Speed | Lower | Higher |
| Max lift height | High (2.0 m) | Low (0.45 m) |
| Load capacity | Higher (rated 500 kg) | Lower (rated 150 kg) |
| Role | Heavy loads, high racks, long trips allowed, leader in cooperative carry | Light loads, fast transport, follower in cooperative carry |
| Config files (`forklift_description/config`) | `forklift_high_lift.yaml` | `forklift_mecanum.yaml` |

Both robots carry: front and rear LiDAR, RGB camera, IMU, wheel odometry, ros2_control for
drive and lift.

The capacity limit must exist in **two places**: in the task manager (a software constraint)
and in the physics (realistic mass, inertia, actuator effort limits). A limit that exists only
in the scheduler is not enough.

Use a common xacro with per-robot parameter files and drive configuration. Do not copy the
robot description files.

## 4. Packages and status of the baseline (Phase 1)

Packages in `src/`:

| Package | Role |
|---|---|
| `forklift_interfaces` | messages, services, actions |
| `forklift_description` | parametric xacro, `forklift_params.yaml`, robot type overlays, ros2_control block |
| `forklift_simulation` | Gazebo worlds (`warehouse.sdf`, `warehouse_open.sdf`, `warehouse_columns.sdf`), sensors, bridge, QR load models |
| `forklift_control` | controllers, `twist_mux`, lift action server, pickup/place skills, rear safety |
| `forklift_localization` | EKF (wheel odometry + IMU) |
| `forklift_perception` | QR detection, decoding, PnP pose |
| `forklift_navigation` | Nav2 / AMCL config, saved maps, footprint manager |
| `forklift_task_manager` | mission configuration, per-robot mission state machine, joint carry |
| `forklift_fleet` | fleet coordinator, task registry, allocator, conflict handling, fleet agent |
| `forklift_bringup` | `sim.launch.py`, `multi_sim.launch.py`, `robot.launch.py`, `sandbox.launch.py`, `mock.launch.py` |
| `forklift_test` | mock and Gazebo integration tests |

| Item | Status | Note |
|---|---|---|
| Remote and branch | ✅ | `origin` = our fork, branch `main`. No `upstream` remote yet. |
| Clean build in an isolated ROS environment | ✅ | 11 packages build, `--symlink-install`. |
| `scripts/check_env.sh` | ✅ | All required dependencies present. RTX 4070 detected. |
| Two-forklift mission, no GUI | ✅ | `MISSION_COMPLETE: delivered 3/3 (BOX_A, BOX_B, BOX_C) in 377 s; 0 conflicts` (simulation time, about 10 min wall-clock, rough real-time factor 0.6). |
| Gazebo GUI starts and shows the warehouse | ✅ | Window opens, mission runs. Visual quality on the hybrid Intel/NVIDIA laptop still to be confirmed (see section 8). |
| Physical pickup and placement (forks lift by contact) | ✅ | The log shows placement 4–5 cm from target. The guard test `test_no_simulator_shortcuts.py` (no teleport, no ground truth in the autonomy code) passes. |
| Nav2, AMCL, EKF, QR perception, rear safety, fleet coordinator | ✅ | They worked in the run above and in the Gazebo test suite of 2026-12-07 ([testing.md](testing.md)). |
| Mecanum wheel dynamics in Gazebo (single robot, free drive, no GUI) | ✅ | `drive_type: mecanum`: 4 large driven wheels, anisotropic friction. Forward, lateral and diagonal motion and in-place turn agree with ground truth within about 1 cm. Branch `feature/mecanum-drive` (merged into `main`). Later runs with a load, with Nav2 and in the fleet mission: see the rows below. |
| Three robot types: `standard`, `high_lift` (2 m lift, tall mast, slow), `mecanum` (fast, 0.45 m lift, short mast, blue) | ✅ | Selected with `robot_type:=` (`robot.launch.py`) and `robot_type.<id>` in `fleet.yaml`. Lift to 3.0 m (the earlier setting) verified in Gazebo with no tilt; the 2.0 m setting works in the fleet missions (the upper rack deck is at 1.30 m, `docs/racks.md`); Mecanum lift limited to 0.45 m (a 0.6 m request is rejected); Mecanum drives 1.2 m/s accurately. Details: `docs/robot_model.md`. |
| Existing 3-box mission with `forklift_1 = high_lift` and `forklift_2 = mecanum` (no GUI) | ✅ | `MISSION_COMPLETE: delivered 3/3 in 216 s; 0 conflicts` after the faster docking settings (before: 315–327 s; standard pair, original settings: 377 s). Docking was about 85 % of the time of one box: pickup 97 s → 47 s and placement 98 s → 50 s (log seconds, one run; the first pickup of forklift_2 took 76 s). The docking speeds are now approach 0.30, insert 0.15, reverse 0.25 m/s (`load_handler.yaml`), and `platform_face_margin` is 0.02 m (was 0.04). Real final pose of the boxes (Gazebo ground truth): 1.9 / 3.2 / 4.8 cm from the target (before: 5.0 / 6.1 / 5.1 cm); the offset in y is about −1.7 cm (before −4 cm). The camera-measured placement error was 4 / 8 / 5 cm (tolerance 15 cm). Earlier investigation: the camera values of 6–9 cm were not caused by the robot types or by the GPU driver. |
| Faster handling: braking profile, in-place alignment, forks move during navigation, Nav2 speed 0.8 m/s, Mecanum sideways alignment (no GUI, clean start) | ✅ | `MISSION_COMPLETE: delivered 3/3`, 0 conflicts, in 127 s and 117 s (two clean runs). Pickup 22–23 / 29 s, placement 23 / 28–29 s (log s). Ground-truth placement error 2.8–2.9 / 4.3–7.4 / 4.1–4.4 cm, no pallet push in these runs. The total time is about the same as the earlier 125 s run (117–127 s): forklift_2 carries 2 of 3 boxes (its chain sets the time). Pallet pushes (12–23 cm) happened in earlier runs: cause open. MPPI Omni for the Mecanum robot: rejected (270 s). Single runs. |
| Pallet push by the differential robot: cause found (steering at the start of the insertion swings the fork tips) and fixed (`insert_lateral_gain: 0`); allocator with capabilities (mass, lift height) and time-based cost | ✅ | Real poses at 10 Hz showed the heading swing −90.3° → −95.1° and a 6–17 cm push in 2 of 3 runs. After the fix: 0.0 cm push, BOX_A error 2.2 / 3.1 cm, missions 117–119 s (2 runs). One run failed in the start-up phase (Nav2 not ready when the task was given; 2 attempts used). Allocator tests: 22 unit tests; not yet tested with a heavier or higher load in Gazebo. |
| Start-up robustness: dispatch only if Nav2 is active (`RobotStatus.nav_ready`), cooldown after a failed task | ✅ | 3 runs: `delivered 3/3` in 119 / 122 / 129 s, no start-up failure (before: 2 of 6 runs lost time or failed), BOX_A not pushed (5 runs in a row after the insertion fix). One robot flapped twice between available and "Nav2 not active" in one run. A robot that never gets Nav2 active still leaves all work to the other robot. |
| Mecanum robot uses MPPI Omni in Nav2 (sideways motion); start-up robustness II: UDP-only DDS, lifecycle starter retry, spawner and BT timeouts, response time limits in the load handler | ✅ | Root cause of the slow MPPI: sampled accelerations 0.8 / 0.5 (now 3.0). First leg 8.2 s (pure pursuit 13 s). 3 runs with the launch default: `delivered 3/3` in 117 / 116 / 116 s, no start-up problem (before: runs of 169–249 s, hangs). The total mission time did not change (forklift_2's two boxes set it). Details: `docs/load_handling.md`. |
| Free drive of the existing warehouse without mission (`sandbox.launch.py`) | ✅ | No Nav2, no mission. GUI view still to be checked by a team member. |
| Unit tests of all packages | ✅ | They pass (the counts of each package are in [testing.md](testing.md)). |
| `colcon test` (all packages, tier 1 and tier 2) | ✅ | Passed on this machine (see section 7a and [testing.md](testing.md)). |
| Gazebo integration tests (tier 3) | ✅ | Run on 2026-12-07: 714 tests in `forklift_test`; the one failing file (`test_sim_fleet_conflicts`) is solved ([testing.md](testing.md)). |
| RViz bringup (`rviz:=true`) | 🗓 | Not tried yet. |

## 5. Architecture direction

- **High level:** fleet coordinator and task manager (allocation, handover decision, cooperative
  orchestration).
- **Low level:** classical controllers (Nav2, formation control, optionally MPC).
- **Machine learning:** later, and only for high-level choices (task allocation, route or
  strategy selection). Do not train RL to control a physically coupled load in Gazebo.

Shared interfaces (topics, actions, config formats) must be agreed **before** two people build
code that depends on each other. Put them in `docs/` and `forklift_interfaces`.

## 6. Team and ownership

| Member | Area | Main work |
|---|---|---|
| 1 | Fleet management | Scheduler, capability model, assignment, handover, cooperative orchestration |
| 2 | Robot models and control | High-lift and low-lift robots, Mecanum conversion, ros2_control, physics, load attachment |
| 3 | Warehouse environment | Racks, stations, load placement, maps, generation tools |
| 4 | Dynamic environment and testing | Actors, obstacle scenarios, metrics, data collection, plots |

The team: Can Karaağaoğlu, Borga Kasapoğlu, İrem Katrağ and Emre Yüksel (ME 48B, Boğaziçi University). Names and the exact split can change. Less experienced members must get real programming tasks
(see "Good first tasks" in section 7), not only documentation.

## 7. To-do list by phase

### Phase 1: Working baseline (all)
- [x] Verify remote, branch, ROS, Gazebo
- [x] Clean isolated build, fix workspace overlay problem (`~/forklift_env.sh`)
- [x] Run the two-forklift mission without GUI (3/3 delivered)
- [x] Gazebo GUI opens
- [ ] **Every team member** repeats the baseline on their own machine
- [ ] Confirm the GUI looks correct on the hybrid Intel/NVIDIA laptop
- [x] Run `colcon test` (tier 1 and 2) and record the result ([testing.md](testing.md))
- [ ] Add the `upstream` remote and keep attribution (see "Licence", section 9)
- [ ] Try `rviz:=true`
- [x] Define branch rules and shared interfaces (section 10; the topic contract is in `docs/architecture.md`)

### Phase 2: Heterogeneous forklifts (Member 2)
- [x] Per-robot parameter overlay and selection in `robot.launch.py` (`robot_type:=`, `forklift_mecanum.yaml`, `forklift_high_lift.yaml`); [x] selection from `fleet.yaml` in `multi_sim.launch.py` (`robot_type.<id>`)
- [x] Different max speeds per robot (the Mecanum robot: Nav2 1.3 m/s, standard 1.0 m/s; raised on 2026-12-13 from 1.0 and 0.8, with more wheel friction: 1.2 on the wheels, the floor and the Mecanum contact, 0.8 on the forks, 1.0 on the loads; measured in regression runs on 2026-12-17/18 (see `testing.md`): Nav2 is limited to 80 % for joint loads and while a robot carries a load); [x] the pickup/place approach speeds depend on the robot type (`load_handler` block of `forklift_mecanum.yaml`)
- [x] High-lift robot: `max_travel` 2.0 m, mast 2.85 m, heavier counterweight, lift effort checked; [x] it places on the upper rack decks at 1.30 m (`racks`, `racks_east`); [ ] the static `east_rack` model (shelves at 1.0 m and 1.8 m) is used by no mission
- [x] Fast robot: lift range 0.45 m and rated load 150 kg
- [x] Payload capacity is a parameter in the physics (lift actuator effort, `rated_load`); [x] use it in the allocator (`max_load_kg`, `max_lift_height`); [x] a box may have its own mass, in the allocator and in Gazebo (`mass` in the mission, `mission:=heavy`)
- [x] Mecanum robot: wheels and joints in xacro, hardware interfaces, `mecanum_drive_controller`, odometry, EKF (done, see `docs/robot_model.md`)
- [x] Mecanum robot: footprint, faster Nav2 limits, pickup/place and the fleet mission (one run)
- [x] Mecanum robot: Nav2 controller that uses lateral motion (MPPI with the Omni motion model); [ ] lateral-motion safety
- [x] Decide and document the Mecanum simulation approach: sphere wheels with anisotropic friction (the Gazebo mecanum demo method)
- [ ] Validate each robot alone, then both together; keep the original diff-drive mission working

### Phase 3: Warehouse expansion (Member 3)
- [x] Racks with several shelf heights and correct collision geometry (`docs/racks.md`)
- [ ] Loading zones, delivery zones, transfer stations
- [ ] Pallets and loads with different weights and sizes (extend mission config with weight, size, required lift height)
- [ ] Narrow and wide aisles, static obstacles
- [x] Generate repeated objects with a script instead of copying SDF by hand (`generate_load_models.py`, `make_open_world.py`)
- [x] New saved maps (`warehouse_open`, `warehouse_columns`); both robots navigate them (`docs/adding_places_and_maps.md`)
- [x] Check that loads can really be picked up and placed on each shelf height (racks mission)
- [x] A big 30 x 32 m hall with a dock and rack aisles (`world:=big`, missions `big`, `big_out`, `big_carry`) and stock boxes, merged into `main` on 2026-12-18

### Phase 4: Task allocation (Member 1)
- [x] Capability model: speed, handling time, lift height, payload for each robot (`fleet.yaml`)
- [x] Hard constraints: payload (`max_load_kg`) and shelf height (`max_lift_height`); [ ] dimensions
- [x] Cost-based scheduler (travel time, handling time, availability: `allocator.py`)
- [ ] Handover decision: direct delivery vs handover at a transfer station
- [ ] Handover sequence: place, release, pick up, verify
- [x] Metrics: completion time, success rate, conflicts, the placement error (ground truth), the distance and the moving, stopped and idle time of each robot: [docs/experiments.md](experiments.md)
- [ ] Compare scheduling strategies

### Phase 5: Cooperative transport (Members 1 and 2)
- [x] Long box supported at two points (one rigid model of two halves with a QR code each; no joints: the load stands on the forks)
- [x] Synchronized motion without a load
- [x] Straight-line transport with a connected load
- [x] Coordinated turning
- [x] Obstacle avoidance while carrying (planner with the footprint of the formation, walking person)
- [ ] Later, optional: friction-based support

### Phase 6: Dynamic obstacles and evaluation (Member 4)
- [x] Check what Gazebo Actors do: we use a block figure (one model) that the LiDAR senses, moved by `scripts/person_walker.py`
- [x] A walking worker on aisle and crossing routes; [x] several (3) roaming people in the regression runs
- [x] Detection by LiDAR and the reaction (stop, pull over, continue) in the fleet layer
- [x] Repeated experiments with CSV and plots (`scripts/run_experiments.py`, `scripts/regress.py`)
- [ ] Plots and a results table for the report

### Phase 7: Optional
- [ ] Reinforcement learning at the high level
- [ ] More advanced cooperative controller (MPC)
- [ ] Extra warehouse scenarios

### 7a. What stays open (2026-12-18)

The project runs in simulation only. Real robots and VDA 5050 are not part of the plan.

**Pallet handover (scenario B): built on 2026-12-20, not measured yet**

Detailed work order and what each part does: [handover_mission_plan.md](handover_mission_plan.md).
In short: three pallets stand side by side on the upper deck (1.30 m) of rack row A of the big
hall; only the high-lift robot reaches them. It takes each pallet to a transfer station on the
floor, and the fast Mecanum robot takes it from there to a dock ramp in the east. The two legs
overlap (pipeline). Run it with `world:=big mission:=big_handover`.
- [x] Floor placement and pickup at a free station: the placement skill has a floor mode (no
      platform face, no depth correction). **Not yet seen in Gazebo.**
- [x] Tasks with two legs in the registry (`via` in the mission YAML); leg 2 waits for leg 1,
      and a failed or held leg 1 stops it.
- [x] Leg-aware allocator: it needed no new rule (the lift height keeps leg 1 with the high-lift
      robot, leg 2 goes to the faster robot that is free). The handover-or-solo decision is the
      mission file, not the allocator.
- [x] QR identity check with the final destination at both legs; one zone for the station, and a
      rule that holds back the next pallet while a station is occupied.
- [ ] Baseline `big_handover_solo` (the high-lift robot does the whole trip) and the same mission
      with handover: at least 5 runs of each, median and range. The planner expects 300 s against
      356 s (16 % less) with the old speeds of `fleet.yaml`; this is **not measured**.
- [ ] A fake-robot test of the coordinator for the two legs (the layers below it have unit tests).
- [ ] Later: the second robot comes from the other side (a QR code on both faces of the box).

**Reliability**
- [x] Run the Gazebo tests (`colcon test --packages-select forklift_test`, about 30 min): done on
      2026-12-07, 714 tests. The one failing file (`test_sim_fleet_conflicts`) showed a wrong test
      outline and a cyclic wait of 34 s; both are solved (6 of 6 runs pass). Details:
      [testing.md](testing.md).
- [ ] Run the whole Gazebo suite again after the last changes (only the fleet, the conflict and the
      mission tests ran again), and the conflict test 15 to 20 times: after the change it passed
      6 of 6, which is a small number.
- [ ] `parameter_bridge` (ros_gz_bridge) can have a segmentation fault when the simulation stops.
      The shutdown check accepts it with a warning; the cause is in ros_gz_bridge.
- [ ] A long regression run (15 to 20 runs) of `mission:=carry`, and a comparison of 2, 3 and 4 m
      for `human_close_memory` (the 3 m come from 6 runs).
- [ ] The rate of false stops in a long run (3 roaming people are in the regression runs).
- [ ] Lateral AMCL bias of +5 to +6 cm at the big-hall dock ramps (not corrected; the insertion depth is). The leader of the joint carry sometimes stops at a wrong staging pose and the retries look again from the same place. A joint load shifted 10 to 18 cm after a placement (about 1 of 20 runs with people). Details: [testing.md](testing.md).
- [ ] The largest localization error of one run was 29 cm / 7 deg (forklift_2, outside the carry);
      the cause is not known. Only one run was measured.
- [ ] Gazebo freezes now and then; the cause is not known.

**Known problems (2026-12-18, each one has evidence in [testing.md](testing.md))**
- [ ] *Joint carry, staging pose.* In about 2 of 20 runs with people, `forklift_1` stops at a wrong
      staging pose (10 cm behind, 4 deg off) and its camera does not see the QR code
      (`BOX_NOT_VISIBLE`). The mission retries look again from the same place. Idea: a retry that
      drives back and approaches again, or a fine correction after the arrival at the staging pose.
- [ ] *Load shifted after a placement.* 10 to 18 cm in about 1 of 20 joint-carry runs with people
      (a person stopped the rear LiDAR during the retreat in one of them). Record the load pose as
      a time series to find the moment.
- [ ] *Load fell from the forks* in 1 of 4 `big_out` runs at the full speed (a 440 s drive). Not seen
      with the 80 % limit while loaded (0 of 3), which is too few runs to be sure.
- [ ] *Lateral AMCL bias at the big-hall ramps* (+5 to +6 cm in x, +6 cm in y for `forklift_1`). The
      insertion depth is corrected, the lateral error is not. Ideas: a fiducial on each platform,
      a better map of the ramps, a lateral check with the side LiDAR.
- [ ] *Human guard livelock.* In one small-hall `racks` run, `forklift_1` alternated "stop for a
      person" and "pull over" for 1200 s and never reached its first box (3 people).
- [ ] *Nav2 start.* A `bt_navigator` start failure (never active) was seen once; the lifecycle
      starter now confirms ACTIVE with two reads and examines earlier nodes after 30 s, which is
      verified in 3 normal launches only.
- [ ] *Fleet estimates are old.* `speed` (0.5 / 0.6 m/s) and `handling_time` in `fleet.yaml` come
      from 2026-11-26; Nav2 is now at 1.0 / 1.3 m/s. Measure them again (needed for the handover
      decision).
- [ ] *The Gazebo test files (`test_sim_*`) were not run after the speed, friction, depth and
      speed-limit changes* (the last full run was 2026-12-07).
- [ ] `big` and `big_carry` were not measured again with the new speeds (only `big_out` was).
- [ ] The test person (`person_roamer.py`) got boxed in twice and was changed twice (sideways step,
      squeeze mode); that it is solved is not proven.

**Missing features (not started)**
- [x] Handover with two legs (see above): built on 2026-12-20, the runs in Gazebo are open.
- [ ] Loading zones and delivery zones as places with traffic rules (the transfer stations of
      the handover are the first places of this kind: one zone, one load at a time).
- [ ] Loads with different weights and sizes in the mission YAML (`weight`, `size`, lift height).
- [ ] The lateral-motion safety of the Mecanum robot.
- [ ] A fiducial on each platform or a contact sensor at the fork backrest (placement accuracy).
- [ ] A metrics logger node (task start, end, distance, CSV) and long regression series
      (15 to 20 runs) for every mission.
- [ ] A static obstacle mission and narrow aisles where the formation planner matters.
- [ ] The static `east_rack` model is used by no mission.

**Map and planner**
- [x] A large hall (`world:=big`, 30 x 32 m); the handover shows its benefit there ([handover_mission_plan.md](handover_mission_plan.md)).
- [ ] A narrow aisle where the planner `Formation` shows its benefit: the columns of the normal
      hall (2.7 m apart) are too tight for the formation of 2.5 m, so `world:=columns` has them
      5 m apart.

**Team and documents**
- [ ] A member who did not write `docs/adding_places_and_maps.md` follows it from start to end.
- [ ] Every team member repeats the baseline on their own machine; `rviz:=true` is not tried yet
      (`colcon test` for all packages passed on this machine: 776 tests, 0 failures).
- [ ] The older pages (for example `multi_robot_coordination.md`) are not reviewed line by line
      for this version.
- [ ] Optional items of phase 7.

### Good first tasks (for less experienced members)
- [x] Write a script that prints the mission result and timing from a run log (`scripts/summarize_experiments.py`)
- [ ] Add weight, size and lift-height fields to the load model and the mission YAML, with a unit test
- [ ] Write the rack and pallet generator script for the warehouse (SDF output)
- [ ] Write a metrics logger node (task start, finish, distance) that saves a CSV
- [x] Make a plot script for the CSV files (`summary.png` of `scripts/summarize_experiments.py`)

## 8. Technical risks and decisions

| Topic | Risk or decision |
|---|---|
| **Cooperative load physics** | Rigid fixed joints to two independent robots over-constrain the system. Decision (done): one rigid load model that stands on the forks of both robots, with no joint (friction carries it). Friction-only support was a risk (sliding, tilting); the runs of `mission:=carry` show that it works (`two_robot_carry.md`). |
| **Mecanum simulation** | A physically accurate roller model is hard and expensive. Decision (done): sphere wheels with anisotropic friction (the limits are in `docs/robot_model.md`). |
| **Leader-follower control** | The diff-drive robot follows the route. The Mecanum robot uses lateral motion to keep its support position. Two independent Nav2 controllers on one rigid load is **not** acceptable; a cooperative controller is needed. It is built: `joint_carry.py` and `joint_sync.py` in `forklift_task_manager` (`two_robot_carry.md`). |
| **Support layout** | Front-back first. Changing layout while the load is lifted is out of scope. |
| **Gazebo Actors** | Actors are animated entities. The LiDAR of Gazebo does not sense them. Decision (done): the test person is one static block figure that `scripts/person_walker.py` moves (`multi_robot_coordination.md`). |
| **High lift** | A taller mast changes the centre of mass, tipping stability, lift effort and collision geometry. |
| **Performance** | Simulation ran at about 0.6x real time (two robots, headless, rough measure). Avoid heavy meshes, high camera resolution and many actors. Physics speed depends on the CPU and physics settings, not only the GPU. |
| **GPU setup** | The laptop has Intel Iris Xe and an NVIDIA RTX 4070. The log shows `libEGL ... failed to create dri2 screen` warnings. Check that rendering is on the intended GPU. |
| **Overlapping ROS workspaces** | See section 9. |
| **Scheduler vs reality** | A feasible plan in the scheduler can still fail in the physics (lift, reach, stability). Test constraints in the simulation. |

## 9. Development environment

- Workspace: `~/warehouse_ws`. Another ROS project exists in `~/learn_rl/linorobot2_ws`. **Do not modify it.**
- `~/.bashrc` may source other workspaces. Overlays can hide or replace packages and can get stored inside `install/setup.bash` at build time (this caused `Package 'forklift_bringup' not found`).
- Use a clean environment. Example helper (kept outside the repo):

  ```bash
  # ~/forklift_env.sh  - reset ROS variables, then source only ROS Jazzy + this workspace
  source ~/forklift_env.sh
  ```

- Build: `colcon build --symlink-install`, **only** from a shell that has only `/opt/ros/jazzy` sourced. Source `install/setup.bash` afterwards.
- Run: `ros2 launch forklift_bringup multi_sim.launch.py gui:=true start_mission:=true`
- Stop: `scripts/stop_sim.sh`
- If Gazebo closes during start-up, the whole bringup shuts down (`on_exit=Shutdown`). Wait 30–60 s for the GUI. Do not press Ctrl+C.
- **Licence:** the project is Apache-2.0. Keep the `LICENSE` file and the upstream copyright notices, mark changed files as changed, and credit the upstream project in our README.

## 10. Git workflow

- One shared fork, four members, **feature branches**, merge to `main` by Pull Request.
- `main` must always build and run the baseline mission.
- Branch names: `feature/mecanum-drive`, `feature/high-lift`, `feature/warehouse-expansion`,
  `feature/task-allocation`, `feature/cooperative-transport`, `feature/dynamic-actors`.
- Before a Pull Request: build is clean, `colcon test` (tier 1 and 2) passes, the baseline mission
  still completes.
- Shared interfaces (topic names, actions, config schemas) are agreed in `docs/` first.
  A change to a shared interface needs a note to the whole team.
- Documentation is part of the work: update this file and the relevant `docs/*.md`.

## 11. Open questions

- What are the payload values for each load class? (A box may have its own mass; the default
  is 30 kg, and the mission `heavy` has a 200 kg box. The robots are rated 500 kg and 150 kg.)
- Where are the transfer stations? (The hall is 16 x 12 m now. A bigger hall is open work, see
  section 7a.)
- Which metrics go into the final report?
- Deadlines and milestones of the course (add dates here).
