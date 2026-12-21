# Mapping, Localization and Navigation

Status: **complete and verified in Gazebo**. The system makes the map with slam_toolbox. It uses
AMCL on the saved map for localization. Nav2 moves the robot to all six staging poses, goes
around obstacles, does recovery behaviors and uses a footprint that changes with the load. During
the joint carry of two forklifts, the planner `Formation` plans for the shape of the whole
formation. All these functions have automated tests (`test_sim_navigation.py`).

## Modes and transform authority

| `mode:=` | Started nodes | `map → odom` | `odom → base_footprint` |
|---|---|---|---|
| `mapping` | slam_toolbox (online async) (and Nav2 with `nav:=true`) | slam_toolbox | EKF |
| `navigation` (default) | map_server + AMCL + Nav2 | AMCL | EKF |
| `none` | no localizer | — | EKF |

The two modes also start `footprint_manager` and `scan_footprint_filter`. The design makes sure
that only one localizer operates at a time. The navigation test makes sure that AMCL publishes
TF and that slam_toolbox does not.

```mermaid
flowchart LR
  SCAN["/scan"] --> FILT["scan_footprint_filter<br/>(self-hits -> NaN)"] --> SF["/scan_filtered"]
  SF --> AMCL & SLAM["slam_toolbox"] & LC["local costmap"] & GC["global costmap"] & CM["collision_monitor"]
  SR["/scan_rear"] --> LC & GC
  BT["bt_navigator"] --> PL["planner_server<br/>GridBased: Smac 2D, r = 0.66 m<br/>Formation: Smac Hybrid (carry)"] & CS["controller_server<br/>Regulated Pure Pursuit"]
  CS -->|cmd_vel_nav| VS["velocity_smoother"] -->|cmd_vel_smoothed| CM -->|/cmd_vel/nav| MUX["twist_mux"]
  BS["behavior_server<br/>spin, backup, wait"] -->|cmd_vel_nav| VS
  FM["footprint_manager<br/>/navigation/set_load_state"] -->|footprint| LC -->|published_footprint| CM
  FM -->|global_costmap/footprint| GC
```

## 1. Mapping procedure (repeatable)
```bash
# terminal 1: the map must not contain loads that move
ros2 launch forklift_bringup sim.launch.py mode:=mapping spawn_loads:=false
# terminal 2: move along the fixed loop through the two aisles, save, align
scripts/build_map.py            # -> src/forklift_navigation/maps/warehouse.{pgm,yaml}
colcon build --packages-select forklift_navigation
```
`build_map.py` does these steps:
1. It moves the robot along a fixed route (south aisle, east end, north aisle, back) with EKF
   odometry.
2. It lets slam_toolbox close the loop.
3. It saves the map with `nav2_map_server map_saver_cli`.
4. It **aligns the map frame with the world and mission frame**. It moves the saved origin by
   the start pose of the mapping (home, (−6, 0, 0)). Thus the mission coordinates are valid
   navigation goals.

The run took 2 min 11 s. The result is 321 × 242 cells at 0.05 m. The map in the repository
passes the alignment checks: the walls, columns, the SHELF_02 front, the east rack front and
the two north racks are all in 10 cm of their world positions. The outlines of the two north
racks were drawn into the image after the mapping run (refer to [racks.md](racks.md)).

The repository has three maps: `warehouse.{pgm,yaml}` (default world),
`warehouse_open.{pgm,yaml}` and `warehouse_columns.{pgm,yaml}`. The script
`src/forklift_simulation/scripts/make_open_world.py` makes the last two from `warehouse.pgm`.
`multi_sim.launch.py world:=<name>` starts the world and the map with the same name.
`sim.launch.py` (one robot) always uses `maps/warehouse.yaml`.

**Why the map does not include the loads:** the loads move during the mission. If they were in
the map, the map would show obstacles at the pickups that are not there, and it would not show
the loads at the shelves. The obstacle layers find the loads during operation.

## 2. Localization (navigation mode)
AMCL uses the differential motion model, the likelihood-field laser model, 500–2000 particles
and `/scan_filtered`. The initial pose is the start pose that the operator knows (the spawn
pose, from `sim.launch.py`; for `multi_sim.launch.py`, the home pose of each robot in
`fleet.yaml`). This is the same as "2D Pose Estimate" in RViz. AMCL does not use ground truth.

## 3. Nav2 configuration for this forklift
* **Kinematics:** differential drive that turns in position. Regulated Pure Pursuit with
  `use_rotate_to_heading` (first turn, then move), `allow_reversing: false` (the front LiDAR
  cannot see behind the robot), 1.0 m/s (`desired_linear_vel`, was 0.8 until 2026-12-13), collision check of the full
  footprint along the path. For a box of a **joint load** the mission node limits Nav2 to 80 % of this
  (`joint_navigation_speed_percent`, topic `speed_limit`, removed for any other box): at the full
  speed the leader stopped 10 cm / 4 deg off its staging pose and its camera could not decode the
  QR code (`BOX_NOT_VISIBLE`, most `carry` runs without people); at the old speeds 10 of 10 worked.
  The same 80 % limit (`loaded_navigation_speed_percent`) applies while a robot **carries** a
  load (between a pickup and the placement of the box): in the big hall, one load fell from
  the forks on a long drive at the full speed (1 of 4 runs), and the 80 % limit costs only about
  10 to 20 % of the time (249 to 292 s, against 232 to 266 s at the full speed and 444 s at the old speeds). The standard and the high-lift robot use these values. The Mecanum
  robot gets its own limits and the MPPI controller with the Omni motion model (1.3 m/s) from the
  `navigation:` section of `forklift_mecanum.yaml` (refer to [robot_model.md](robot_model.md)).
* **Planner `GridBased`** (default): Smac 2D on a global costmap. This costmap has a 16-sided
  polygon as footprint (inscribed radius 0.66 m). The radius is the widest part of the
  footprint (the drive-wheel spheres, 0.61 m) plus 5 cm. Smac 2D sees the polygon as a circle. Thus the
  paths stay away from obstacles on the sides. The footprint checks of the controller and the
  turn clearance at the staging poses (verified offline against the map) cover the long axis.
* **Planner `Formation`** (joint carry): `SmacPlannerHybrid`, DUBIN motion model (forward only),
  minimum turning radius 1.2 m. It checks the footprint polygon of the costmap at each heading.
  While two forklifts carry one load, `footprint_manager` publishes the polygon of the whole
  formation (the robot, the load and the partner beside it) to `global_costmap/footprint`. After
  the release, it publishes the circle again. The mission manager of the leader selects the
  planner with the topic `planner_selector` (the default BT has a `PlannerSelector`). Refer to
  [two_robot_carry.md](two_robot_carry.md).
* **Footprint (forks and load):** concave polygons in `config/footprints.yaml`. They cover the
  chassis, the drive-wheel collision spheres (±0.61 m locally), the mast and the 1.0 m forks. A
  test projects each URDF collision primitive and makes sure that it is 2 cm or more inside the
  polygon. The *loaded* polygon makes the fork section wider to cover a 0.8 m pallet.
  `footprint_manager` changes the footprint of the local costmap on `/navigation/set_load_state`
  (std_srvs/SetBool). For a joint load, it uses the side of the partner from the topic
  `navigation/joint_side`. The collision monitor and the scan filter use the same footprint.
  The Mecanum robot has its own file, `config/footprints_mecanum.yaml` (wider rear section).
* **LiDAR self-filter:** when the forks are down, the fork shanks give returns of 0.17–0.19 m
  at ±61°, in the footprint. Without the filter, the collision monitor would always see a
  collision, and SLAM/AMCL would add the robot to the map. `scan_footprint_filter` sets the
  returns in the current footprint (+5 cm) to NaN.
* **Safety chain:** velocity smoother (≤ 1.0 m/s, acceleration 1.0 m/s², deceleration 0.5 m/s², the limit from the
  tip-over analysis; the braking distance from 1.0 m/s is 1.0 m, the collision monitor looks 1.2 m ahead), then collision monitor (footprint "approach", 1.2 s horizon), then
  twist_mux (the e-stop has a higher priority than Nav2).
* **The local costmap includes the static map.** Thus the recoveries that move to the rear
  (BackUp 0.30 m) know about the walls in the blind rear sector of the front LiDAR.
* **Rear LiDAR and peers in the costmaps.** Both costmaps use `/scan_rear` as a second
  observation source. A robot of the fleet also gets the topic `fleet/peer_obstacles` (outlines
  of the other robots) in both costmaps (`add_peer_obstacles` in `robot.launch.py`).
* **Recoveries:** the default Nav2 BT (clear costmaps, spin, wait, back up; 6 retries).
* **Lifecycle bringup:** `forklift_navigation/lifecycle_starter`, not `nav2_lifecycle_manager`.
  In one full-suite run, the AMCL reply to `configure` was lost
  (`failed to send response to /amcl/change_state (timeout)`, a Fast DDS startup race). The
  Jazzy lifecycle manager has no timeout and no retry. Thus localization did not become active.
  The starter reads the state of each node again after each request and tries again. A lost
  reply does not stop it. The starter does not use Nav2 bond monitoring. To restart nodes,
  start the launch again. A node is ACTIVE only after two reads in a row (0.5 s apart), and a
  node that is not ACTIVE after `stall_timeout` (30 s) makes the starter examine the nodes
  before it again. Reason: in one big-hall launch (2026-12-18), the starter read
  "controller_server: active" 3 s after the start, but that node never configured; then
  `bt_navigator` could not find `follow_path` and was activated again every 10 s, and the mission
  did not start (1500 s). The cause of the wrong answer is not known (a wrong or old service
  response is the probable reason).

## 4. Staging poses
The mission configuration gives the staging poses (`MissionConfig.pickup_staging /
destination_staging`). At each pose, the robot points to the load or the platform, and the
fork tips are 0.8 m in front of the pallet front.

| Staging pose | x | y | yaw |
|---|---|---|---|
| BOX_A / BOX_B / BOX_C pickups | −3.0 / 0.0 / 3.0 | −2.02 | −90° |
| SHELF_01 / SHELF_02 / SHELF_03 | −3.0 / 0.0 / 3.0 | 2.72 | +90° |
| RACK_W_* / PICK_RACK_W_* and RACK_E_* / PICK_RACK_E_* (two-level racks) | −5.2 / 5.2 | 2.72 | +90° |

## 5. Verified results (Gazebo, `test_sim_navigation.py`; last configuration, 3 runs)

These runs used the earlier Nav2 settings (0.4 m/s, goal tolerance 0.08 m / 0.06 rad). The
current settings are 1.0 m/s and 0.15 m / 0.15 rad.

| Check | Result |
|---|---|
| TF | `map → odom` (only AMCL), `odom → base_footprint` (EKF), robot tree; initial AMCL error < 10 cm |
| Staging tour (A pickup → SHELF_01 → B → SHELF_03 → C → SHELF_02) | 6/6 SUCCEEDED in each run (8 runs in total during development); 16–27 s for each leg |
| Last pose compared with ground truth | 2.1–13.7 cm, 0.0–4.9° in all runs (tolerance 15 cm / 5°; goal checker 8 cm / 3.4° and AMCL error) |
| Localization along the tour (~700–800 samples at 5 Hz, with turns, AMCL compared with ground truth at the same time) | median 3.0–3.6 cm, maximum 6.4–8.3 cm; yaw median 0.16–0.19°, maximum 0.94° |
| Collisions (true footprint against mapped obstacles, parked loads, test crate) | none |
| Loaded footprint | costmap fork section 0.28 → 0.43 m; navigation to home was successful; changed back |
| Dynamic obstacle (0.7 m crate on the path) | the LiDAR saw it, Nav2 made a new path around it, the robot got to the goal, no contact |
| Goal that the robot cannot reach (in a column) | ABORTED after 16 recovery attempts, no collision |

Offline tests (`forklift_navigation/test/test_navigation_config.py`, 44 tests): footprints
against the URDF and the pallet dimensions, the global costmap polygon, the `Formation` planner
configuration, self-filter geometry, stamped command chain, speed limits, frames, map alignment,
clear aisles, no loads in the map, and turn space at each staging pose. Other tests in the
package: `test_robot_type_footprints.py` (15 tests, Mecanum footprints),
`test_joint_footprint.py` (8 tests, formation polygon) and `test_lifecycle_starter.py` (6 tests).

### Localization spikes: the cause was the EKF, not AMCL
Full-suite runs showed temporary localization errors of 16–19 cm at home during the first
turn. First I thought that AMCL caused them, because the scan geometry is weak there. I tuned
AMCL (alphas 0.02, 190 beams), and then gave it an accurate initial pose. **These changes did
not solve the problem.** Data from a failed run showed:

* ground truth: the robot moves away correctly (x −6.000 → −5.84);
* wheel odometry: correct (+0.16 m);
* **EKF:** the heading and the velocity were correct, but its *position* moved
  **0.3–0.5 m to the rear**. Its own velocity cannot cause this. Thus the error was in the
  filter. AMCL only followed it.

Controlled tests, first leg from home without loads:

| EKF configuration | Runs with a jump |
|---|---|
| original (smoothing on) | 4–6 of 10 |
| smoothing of lagged data off | 6 / 10 (not the cause) |
| no IMU fusion | 0 / 6 |
| IMU on, acceleration-state process noise ≈ 0 | **0 / 6** |

No sensor measures acceleration here. Thus it was incorrect to let the ax/ay/az states change
freely. The solution sets their process noise to ≈ 0. This solution keeps the fusion of the
gyro yaw rate, which corrected an 11° heading error from wheel slip. The AMCL tuning and the
accurate initial pose stay: they are correct, but they were not the solution. The lifecycle
starter publishes the initial pose with a 5 cm / 2° uncertainty.

### Recovery after a Nav2 server crash
In one full-suite run, the Nav2 `planner_server` had a segfault (exit code −11) during its
configure transition, in the Nav2 binary. This occurs in approximately 1 of 40 launches. There
was no core dump, so the cause is not known. The bringup stopped, and the test did not start.
Now:

* the six Nav2 servers operate with `respawn: true` (2 s delay);
* `lifecycle_starter` continues to monitor after the startup. If a node is in a state that is
  not ACTIVE (a respawned process starts UNCONFIGURED), the starter configures and activates it
  again.

Verification: a SIGSEGV was sent to `planner_server` one time during startup and two times
after activation. Each time, the server recovered, and the next NavigateToPose goal was
successful. No processes stayed after the shutdown. The localization nodes (map_server, AMCL)
do not respawn: a restarted AMCL does not know the robot pose. Thus that crash must stay
visible. The tests show a recovered Nav2 crash as a WARNING line.

## Limitations
* **The staging accuracy is approximately 15 cm** (goal tolerance 0.15 m and AMCL error). This is
  sufficient to see the QR code (perception range 2.25–4.25 m), but not to insert the forks.
  The camera-guided approach removes this error.
* **Rear blind area for Nav2:** Nav2 reverses only with the 0.30 m BackUp of the BT at
  0.15 m/s. It checks this motion against the static map and the rear LiDAR scan (both costmaps
  use `/scan_rear`). The rear LiDAR and `rear_safety` also guard this motion (refer to
  [multi_robot_coordination.md](multi_robot_coordination.md#rear-lidar)).
* **The planner circle is conservative:** the planner thinks that passages narrower than
  1.32 m are blocked, but the real chassis is 0.92 m wide. The warehouse aisles are
  approximately 4 m wide.
* **The loaded footprint must be set.** The task manager sets it. If it is not set, the width
  of the pallet has no protection.
* **AMCL needs a correct initial pose.** Global localization (kidnapped robot) is not
  configured.
* **Weak geometry at home:** at home, the robot looks along the hall, so the scan does not
  constrain x well. AMCL uses odometry there. An odometry fault (for example the EKF problem
  above) goes directly into the map pose.
* **The spin recovery needs approximately 1.5 m of turn space** around the drive axle. The
  aisles have this space. The collision checks of the behavior server guard the other areas.
* **People:** Nav2 sees a person only as a LiDAR obstacle. The fleet coordinator keeps the robots
  away from people (person layer, refer to
  [multi_robot_coordination.md](multi_robot_coordination.md)).
* **Only Gazebo:** the map, the tuning and the times are simulation results.
