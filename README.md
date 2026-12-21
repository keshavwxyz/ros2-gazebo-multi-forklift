# Cooperative Multi-Robot Warehouse Logistics

**Two autonomous forklifts in a Gazebo warehouse: fleet coordination, QR-guided pallet handling,
and a joint carry of one long load.**

ME 48B course project, Boğaziçi University (Department of Mechanical Engineering).

| Team member |
|---|
| Can Karaağaoğlu |
| Borga Kasapoğlu |
| İrem Katrağ |
| Emre Yüksel |

Built with **ROS 2 Jazzy** and **Gazebo Sim (Harmonic)** on Ubuntu 24.04. The project is a fork
of [keshavwxyz/ros2-gazebo-multi-forklift](https://github.com/keshavwxyz/ros2-gazebo-multi-forklift)
(Apache-2.0). See [Credits](#credits).

<p align="center">
  <img src="docs/media/teaser.gif" alt="A forklift aligns its forks with a QR-labelled pallet in Gazebo" width="800">
</p>

## What the system does

Two forklifts with **different drives** work in one warehouse: `forklift_1` is a high-lift
differential-drive robot, `forklift_2` is a fast Mecanum robot. A fleet coordinator gives them the
boxes of a mission. Each forklift then works alone with its own sensors (camera, front and rear
LiDAR, IMU, wheel odometry):

1. It drives to the pickup with Nav2 and finds its position with an EKF and AMCL.
2. It reads the QR code of the box with its camera. The code gives the box and the destination.
3. It puts its forks into the pallet pockets and lifts the pallet by contact. The simulator does
   not move any load.
4. It drives to the destination, puts the pallet down, and checks the result with the LiDAR and
   the camera.

| Feature | What it means | Where to read |
|---|---|---|
| Fleet coordination | Task registry, allocation by capability and cost, zone reservations, heartbeats, conflict rules and deadlock recovery. | [multi_robot_coordination.md](docs/multi_robot_coordination.md) |
| Different robots | Differential and Mecanum drive; lift heights of 2.0 m and 0.45 m; the allocator knows load and lift limits. | [robot_model.md](docs/robot_model.md) |
| Racks | Two-level racks, a carriage camera, pickups from a rack. | [racks.md](docs/racks.md) |
| **Pallet handover** | A pallet on a rack deck that only the high-lift robot reaches goes to a **transfer station on the floor**; the fast Mecanum robot takes it from there to the dock. Two legs for one box, the second one starts when the first is verified at the station. | [handover_mission_plan.md](docs/handover_mission_plan.md) |
| **Joint carry** | Both forklifts carry **one 2.4 m, 75 kg load** at the same time (leader and follower, a rigid formation, synchronous pickup, drive and placement, retries after a failed step). | [two_robot_carry.md](docs/two_robot_carry.md) |
| People | A walking person always has the priority: the robots stop, pull over, and continue. A test person walks in the hall. | [multi_robot_coordination.md](docs/multi_robot_coordination.md) |
| Safety | A rear LiDAR guards all reverse motion; an e-stop works through `twist_mux`. | [multi_robot_coordination.md](docs/multi_robot_coordination.md) |
| Regression check | One command runs a mission many times and judges each run. | [testing.md](docs/testing.md) |
| Easy to extend | Places, boxes and a bigger hall are added with files and one script, not with code. | [adding_places_and_maps.md](docs/adding_places_and_maps.md) |

## Film

[![Watch the film: two autonomous forklifts complete the warehouse mission](docs/media/poster.jpg)](docs/media/forklift_fleet_film.mp4)

**[▶ Watch the full film (1 min 56 s, 1080p)](docs/media/forklift_fleet_film.mp4)**
· **[▶ Multi-angle time-lapse (6x speed)](docs/media/multi_angle_timelapse.mp4)**

The film comes from the upstream project (it is in the first commit of this repository). It shows
one continuous run of the three-box mission of that version, before our robot types, racks and
joint carry. Eight synchronized Gazebo cameras recorded it (they have no collision and do not
affect the robots). Result of that run:
`MISSION_COMPLETE: delivered 3/3 (BOX_A, BOX_B, BOX_C) in 382 s; 0 conflicts`.

## Results

All values come from Gazebo runs. The ground truth of the simulator is used only to measure the
result, never by the robots.

| | Result |
|---|---|
| Three-box mission, one standard forklift | 3/3 delivered in 578 s (simulation time) |
| Three-box mission, two standard forklifts | 3/3 delivered in 378 s, 32 % faster; placement error 4.7 / 5.3 / 5.2 cm; 0 overlaps |
| Same mission, faster handling and the two robot types | 3/3 delivered in about 120 s (two clean runs: 127 s and 117 s) |
| Head-on conflict test | 3 conflicts, each solved in less than 1 s |
| Joint carry (`mission:=carry`) | 5 of 6 regression runs pass, 149 to 236 s; each load within 3.6 cm and 1.7° of its target while a person walks in the hall |
| Position estimate during the joint carry | median 2.7 to 3.8 cm, 95 % below 5.8 cm, heading below 1.3° |

The test pages give the full data and the failures that we found and solved:
[testing.md](docs/testing.md), [two_robot_carry.md](docs/two_robot_carry.md),
[experiments.md](docs/experiments.md).

## Quick start

### Requirements

* Ubuntu 24.04, ROS 2 Jazzy (desktop), Gazebo Harmonic (`ros-jazzy-ros-gz`)
* A GPU for the camera and LiDAR rendering

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-xacro \
  ros-jazzy-cv-bridge python3-opencv
scripts/check_env.sh          # checks that everything is installed
```

### Build

```bash
source scripts/env.sh                 # ROS, this workspace, offline schema catalog for lint
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

### Run

```bash
# The three-box mission with two forklifts (headless; add gui:=true rviz:=true to look at it)
ros2 launch forklift_bringup multi_sim.launch.py start_mission:=true

# The pallet handover: forklift_1 brings three high pallets to the transfer stations,
# forklift_2 drives them to the dock ramps
ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=big_handover \
     start_mission:=true gui:=true

# The two forklifts carry one long load together
ros2 launch forklift_bringup multi_sim.launch.py world:=open mission:=carry start_mission:=true

scripts/stop_sim.sh                   # stop every simulation process
```

| Argument | Values |
|---|---|
| `mission:=` | `default` (3 boxes to the shelves), `racks` (3 boxes to the two-level racks), `carry` (the joint carry), `big`, `big_out`, `big_carry`, `big_handover` (the pallet handover) and `big_handover_solo` (its baseline) (for `world:=big`), `heavy` (BOX_C weighs 200 kg, so only forklift_1 may take it), the name of another variant `warehouse_mission_<name>.yaml` (for example `racks_east`), or the path of a mission file |
| `world:=` | `default` (the warehouse with two columns), `open` (no columns, wide places for the big load), `columns` (the same, the columns 5 m apart), `big` (a warehouse of 30 x 32 m with a dock and two rack aisles, use it with `mission:=big`, `big_out`, `big_carry` or `big_handover`), or the name of your own `worlds/warehouse_<name>.sdf` |
| `gui:=true`, `rviz:=true` | the Gazebo window and RViz |
| `start_mission:=true` | start the fleet mission when the robots are ready; without it send the goal yourself |

Watch the fleet:

```bash
ros2 topic echo /fleet/status          # tasks, owners, robots, reservations
ros2 topic echo /fleet/conflicts       # each conflict and its solution
```

More commands (mapping, teleop, single skills, one forklift only, e-stop):
[docs/gazebo_setup.md](docs/gazebo_setup.md) and [docs/mission.md](docs/mission.md).

### Check that nothing broke

```bash
colcon build --symlink-install --cmake-args -DFORKLIFT_SIM_TESTS=OFF   # without the Gazebo tests
colcon test && colcon test-result --verbose                            # unit and mock tests (no GPU needed)
python3 scripts/regress.py --mission carry --world open --runs 5    # a mission, many runs
```

`regress.py` runs the mission in Gazebo with a person who roams the whole hall (random goals, own route
planning; `--walker person_walker.py` gives the old to-and-fro walk) and says for each run if all boxes
arrived, each load stands within 10 cm and 5° of its target, and nobody was touched. It can also
make faults on purpose (`--hook PLACE=BOX_M1`, `--cancel-nav`) to test the recovery.

## Add places and a bigger hall

The next group can enlarge the map and add targets without changing the code. Follow
[docs/adding_places_and_maps.md](docs/adding_places_and_maps.md): coordinates, a new pickup or
destination, a new box, a joint load, a bigger hall, the free-space rules, the checks to run, and a
table of the usual errors.

## Architecture

```mermaid
flowchart TB
  C["fleet_coordinator<br/>task registry · allocator · reservations · conflicts · people"]
  subgraph R1["/forklift_1"]
    A1[fleet_agent] --- M1[mission_manager] --- L1[load_handler]
    M1 --- N1[Nav2 + AMCL + EKF] --- S1[rear_safety]
    P1[qr_detector]
  end
  subgraph R2["/forklift_2"]
    A2[fleet_agent] --- M2[mission_manager] --- L2[load_handler]
    M2 --- N2[Nav2 + AMCL + EKF] --- S2[rear_safety]
    P2[qr_detector]
  end
  A1 -- "fleet/robot_status 2 Hz" --> C
  A2 -- "fleet/robot_status 2 Hz" --> C
  C -- "mission/run · pause/resume · navigate_to_pose · backup" --> M1
  C -- "mission/run · pause/resume · navigate_to_pose · backup" --> M2
  M1 <-- "joint carry: sync points" --> M2
  G[(Gazebo Harmonic: warehouse, forklifts, QR-labelled pallets)] --> R1 & R2
```

Read [docs/architecture.md](docs/architecture.md) for the layers and the topic contract.

## Documentation

| Topic | Page |
|---|---|
| **Start here** | [PROJECT_PLAN.md](docs/PROJECT_PLAN.md): goals, status, to-do list of the team |
| Design | [architecture.md](docs/architecture.md), [system_design.md](docs/system_design.md), [coordinate_frames.md](docs/coordinate_frames.md) |
| Robots and sensors | [robot_model.md](docs/robot_model.md), [sensor_setup.md](docs/sensor_setup.md), [perception.md](docs/perception.md) |
| Navigation and handling | [navigation.md](docs/navigation.md), [load_handling.md](docs/load_handling.md), [racks.md](docs/racks.md), [mission.md](docs/mission.md) |
| Fleet | [multi_robot_coordination.md](docs/multi_robot_coordination.md), [two_robot_carry.md](docs/two_robot_carry.md), [handover_mission_plan.md](docs/handover_mission_plan.md) |
| Operation | [gazebo_setup.md](docs/gazebo_setup.md), [adding_places_and_maps.md](docs/adding_places_and_maps.md) |
| Demonstration | [demo_recording.md](docs/demo_recording.md): the shot list for the video of the talk |
| Tests and data | [testing.md](docs/testing.md), [experiments.md](docs/experiments.md) |
| Rules for changes | [CONTRIBUTING.md](CONTRIBUTING.md) |

## Repository layout

```
├── docs/                      design documents; media/ has the film and the time-lapse
├── scripts/                   env.sh, check_env.sh, stop_sim.sh, regress.py (regression check),
│                              run_experiments.py, summarize_experiments.py, build_map.py (map
│                              builder), person_test.py, person_roamer.py, person_walker.py,
│                              load_truth.py,
│                              loc_error.py
├── src/
│   ├── forklift_interfaces/   messages, services, actions
│   ├── forklift_description/  parametric xacro, ros2_control block, robot types
│   ├── forklift_simulation/   Gazebo adapter: worlds (default, open, columns), sensors, bridge, QR load models
│   ├── forklift_control/      controllers, twist_mux, lift action server, pickup/place skills, rear safety
│   ├── forklift_localization/ EKF (wheel odometry + IMU)
│   ├── forklift_perception/   QR detection, decoding, validation, PnP pose
│   ├── forklift_navigation/   Nav2, AMCL and SLAM configuration, saved maps, footprint manager, scan self-filter
│   ├── forklift_task_manager/ mission files, mission state machine, joint carry (leader and follower)
│   ├── forklift_fleet/        fleet coordinator, task registry, allocator, conflicts, people layer, fleet agent
│   ├── forklift_bringup/      sim, multi_sim, robot, sandbox and mock launch files
│   └── forklift_test/         mock and Gazebo integration tests, regression rules
└── .github/workflows/         CI (build and tests without a simulator)
```

## Credits

* Base: [keshavwxyz/ros2-gazebo-multi-forklift](https://github.com/keshavwxyz/ros2-gazebo-multi-forklift),
  Apache-2.0. Our fork keeps its license and its copyright notices.
* The team added the Mecanum and high-lift robots, the racks and the carriage camera, the
  capability-based allocation, the people layer, the open worlds, the joint carry of one load by two
  forklifts, the regression tool, and the documents.
* Course: ME 48B, Boğaziçi University.

## Writing standard

The README files, the code comments and the docstrings use ASD-STE100 Simplified Technical
English, Issue 9.

## License

Apache-2.0
