# Mission Manager

`forklift_task_manager` does the full autonomous mission. It identifies each box from its QR
code, moves the box to the destination that the code gives, and then moves the robot back to
home. The commands below start one robot with the default mission (`sim.launch.py`). For two
robots and the other missions, refer to "Missions of the fleet launch" below.

```bash
source scripts/env.sh && source install/setup.bash
ros2 launch forklift_bringup sim.launch.py start_mission:=true          # the mission starts immediately
# or start and control the mission manually:
ros2 launch forklift_bringup sim.launch.py rviz:=true
ros2 action send_goal --feedback /mission/run forklift_interfaces/action/RunMission "{}"
ros2 action send_goal /mission/run forklift_interfaces/action/RunMission "{box_ids: [BOX_C]}"
ros2 service call /mission/pause  std_srvs/srv/Trigger
ros2 service call /mission/resume std_srvs/srv/Trigger
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"     # emergency stop
ros2 topic echo /mission/status
```

Each mission writes a JSON record (states, results, QR tasks, deliveries, failure reason) to
`~/.ros/forklift_missions/`.

## Architecture

| Layer | Owner | Function |
|---|---|---|
| State machine | `mission_fsm.py` (pure Python) | transitions, retries, failure policy, pause / e-stop, mission record |
| Executor | `mission_node.py` (`mission_manager`) | does each state with ROS: Nav2, perception, skills; timeouts |
| Skills | `forklift_control/load_handler.py` | pickup and placement |
| Navigation | Nav2 | travel between staging poses; no task logic |

The state machine does no I/O. Thus unit tests can simulate the results and check each
transition and each recovery path (`test/test_mission_fsm.py`, 27 tests). This includes paths
that are difficult to cause in Gazebo.

## States

```
IDLE → INITIALIZE → CHECK_SYSTEMS → LOCALIZE → SELECT_NEXT_BOX
  ┌─→ NAVIGATE_TO_PICKUP → DETECT_AND_IDENTIFY_BOX → PICKUP → NAVIGATE_TO_DESTINATION
  │     → PLACE_BOX → UPDATE_MISSION_STATE → SELECT_NEXT_BOX ─┐
  └──────────────────────── next box ─────────────────────────┘
SELECT_NEXT_BOX (no box) → RETURN_HOME → MISSION_COMPLETE | MISSION_FAILED
any → PAUSED / EMERGENCY_STOP → (resume) the same state again;  any → CANCELED
```

During the skills, `/mission/status` shows smaller phases from the skill feedback:
`APPROACH_BOX`, `ALIGN_FORKS`, `PICKUP`, `VERIFY_PICKUP`, `ALIGN_FOR_PLACEMENT`, `PLACE_BOX`,
`VERIFY_PLACEMENT`.

| State | Success condition | Failure codes |
|---|---|---|
| INITIALIZE | The Nav2, pickup, place and lift action servers are available | SYSTEMS_UNAVAILABLE |
| CHECK_SYSTEMS | New data on `/scan`, `/imu/data`, `/odometry/filtered`, `/fork/state` and QR detector output | SENSOR_UNAVAILABLE |
| LOCALIZE | `/amcl_pose` variance < 0.05 m² / 0.05 rad², and TF map→base_footprint is available | LOCALIZATION_FAILED |
| NAVIGATE_TO_PICKUP | Nav2 gets to the pickup staging pose of the box | NAVIGATION_FAILED, TIMEOUT |
| DETECT_AND_IDENTIFY_BOX | A **valid** QR detection of the selected box. Its decoded destination becomes the task. | BOX_NOT_VISIBLE, QR_UNREADABLE, IDENTITY_MISMATCH |
| PICKUP | PickupLoad is successful (identity, alignment, lift and weight are verified) | the error codes of the skill |
| NAVIGATE_TO_DESTINATION | Nav2 (loaded footprint) gets to the staging pose of the decoded destination | NAVIGATION_FAILED, DESTINATION_INVALID |
| PLACE_BOX | PlaceLoad is successful (released, moved back empty, the camera sees the box at the destination) | the error codes of the skill |
| RETURN_HOME | Nav2 gets to home | NAVIGATION_FAILED |

**Perception gives the task.** The mission order (BOX_A, BOX_B, BOX_C) and the pickup
locations come from the mission configuration. The destination comes from the decoded QR code
of the box. The perception node compares the payload with the configuration and refuses
unknown boxes or destinations. The autonomy code does not use simulator names or poses. The
test `test_no_simulator_shortcuts` makes sure of this.

## Recovery policy

* **Retries** (`config/mission_manager.yaml`): for temporary failure codes (navigation failure,
  box not visible, alignment, pickup not verified, …), the mission does the same state again.
  The limit is 2 retries for navigation and detection, and 1 retry for the skills. The counter
  goes back to zero when the state is successful.
* **Skip the box:** if the robot cannot pick up a box (box not found, incorrect identity, no
  more retries) and the forks are empty, the mission marks the box as failed and goes to the
  next box. The robot still goes back to home, but the result is MISSION_FAILED, with a list of
  the boxes that are not delivered.
* **Stop:** the mission stops immediately with MISSION_FAILED in these conditions: any failure
  while the forks hold a load, and any failure that gives an unknown load state (LIFT_FAILED,
  INSERTION_BLOCKED, PLACEMENT_NOT_VERIFIED, NOT_CARRYING, a skill timeout). The robot stays in
  its position for an operator. It is not safe to continue with an unknown load state.
* **Pause:** during navigation and detection, the pause is immediate. The mission cancels the
  Nav2 goal, the robot stops, and the state starts again when you resume. During pickup and
  placement, the pause waits until the skill is complete. A stop with the forks half in a
  pallet is more dangerous than the completion of a short, supervised manipulation.
* **Emergency stop** (`/estop` true): twist_mux immediately stops all motion, and the mission
  cancels the active action. To resume, send `/estop` false and then `/mission/resume`. After
  an interrupted pickup or placement, the mission refuses to resume (MISSION_FAILED, operator
  check), because the load state is not known.
* **Cancel** (action cancel): the mission cancels the active action, and the result is
  CANCELED.

## Results (Gazebo, `test_sim_mission.py` and manual runs)

| Run | Result | Placement error to the destination (ground truth) | Home | Time |
|---|---|---|---|---|
| manual 1 (before the lift solution) | MISSION_FAILED at BOX_B pickup: `LIFT_FAILED` (correct safe stop) | BOX_A 1.5 cm | n/a | 199 s sim |
| manual 2 | MISSION_COMPLETE 3/3 | 4.7 / 3.1 / 0.5 cm | 3.6 cm | 591 s sim, 614 s wall |
| suite 1 (with pause/resume) | MISSION_COMPLETE 3/3; **test failed**: BOX_B 10.7 cm > 10 cm limit | 3.1 / 10.7 / not shown | 2.3 cm | 620 s wall |
| suite 2 (with pause/resume) | MISSION_COMPLETE 3/3; test passed | 3.7 / 2.2 / 0.7 cm | 2.7 cm | 591 s wall |

In each completed run:
* The destinations came from the decoded QR payloads (BOX_A→SHELF_01, BOX_B→SHELF_03,
  BOX_C→SHELF_02).
* Each box was level (tilt 0.0°) at z = 0.250 m on its platform.
* The maximum box speed was 0.46 m/s (robot limit then 0.4 m/s; no teleport).
* A pause during travel stopped the robot (0.000 m/s) in 4 s, and the resume continued the
  same leg.

The JSON mission records are in `~/.ros/forklift_missions/`. These runs used the Nav2 speed of
0.4 m/s. The current speed is 1.0 m/s (refer to [navigation.md](navigation.md)).

## Missions of the fleet launch

`multi_sim.launch.py` starts one `mission_manager` for each robot (namespace `forklift_1`,
`forklift_2`, for example `/forklift_1/mission/run`) and a fleet coordinator. With
`start_mission:=true`, the coordinator starts the fleet mission. You can also send a goal to
`/fleet/run` (`RunMission`). The record of each robot is in `~/.ros/forklift_missions/<namespace>/`.

The argument `mission:=` selects the mission file in `forklift_task_manager/config`. The launch
sets the environment variable `FORKLIFT_MISSION_FILE`.

| `mission:=` | File | Content |
|---|---|---|
| `default` | `warehouse_mission.yaml` | the three boxes of this document |
| `racks` | `warehouse_mission_racks.yaml` | three boxes to the two-level racks ([racks.md](racks.md)) |
| `racks_pick`, `racks_east` | `warehouse_mission_racks_pick.yaml`, `warehouse_mission_racks_east.yaml` | pickup from a rack deck, east rack ([racks.md](racks.md)) |
| `carry` | `warehouse_mission_carry.yaml` | two robots carry one big load ([two_robot_carry.md](two_robot_carry.md)) |
| `big`, `big_out`, `big_carry` | `warehouse_mission_big*.yaml` | the big hall, with `world:=big` ([adding_places_and_maps.md](adding_places_and_maps.md)) |
| `big_handover` | `warehouse_mission_big_handover.yaml` | the pallet handover: two legs for each box ([handover_mission_plan.md](handover_mission_plan.md)) |
| `big_handover_solo` | `warehouse_mission_big_handover_solo.yaml` | the same pallets without a station: the baseline of the comparison |
| `heavy` | `warehouse_mission_heavy.yaml` | the default boxes, but BOX_C weighs 200 kg: only forklift_1 (500 kg) may take it |

### The mass of a box

Every box has the mass `load.mass` (30 kg), unless the box gives its own `mass` (kg, > 0):

```yaml
boxes:
  - {id: BOX_C, destination: SHELF_02, pickup: PICK_01, mass: 200}
```

The fleet coordinator gives the allocator the mass of each box (`MissionConfig.box_mass()`), so a
box heavier than the `max_load_kg` of a robot (`fleet.yaml`: 500 kg and 150 kg) is never given to
that robot. A box with its own mass also has its own Gazebo model with that mass
(`MissionConfig.load_model()`, for example `qr_load_box_c_200kg`), and the lift check after a
pickup expects the mass of the box. The other missions keep the 30 kg models.

### Handover: a box with two legs

A box can name a transfer station:

```yaml
transfers:                     # places of the hall: on the floor, a pickup *and* a destination
  TRANSFER_1: {x: -12.0, y: 3.0, yaw: -1.5708}
boxes:
  - {id: BOX_R, destination: OUT_1, pickup: PICK_A1_HIGH, via: TRANSFER_1}
```

`via` splits the work in two legs: `pickup -> station` and `station -> destination`. The QR
label still names the **final** destination (`BOX_R:OUT_1`), so the identity check is the same
on both legs, and a label that names a station is refused.

The fleet coordinator gives each leg to a robot of its own and sends the number of the leg with
the goal (`RunMission.leg`: 1 or 2). It sends the second leg only after the camera of the first
robot has verified the pallet at the station. `leg: 0`, the default of a goal that you send by
hand, means "the whole trip": the robot drives from the pickup to the destination and ignores
the station. The mission manager drives to the station on leg 1 (`leg_destination()`), and the
pickup skill gets the place of the leg in `PickupLoad.pickup_id`.

The argument `world:=default|open|columns` selects the world and the map. The `carry` mission
needs `world:=open` or `world:=columns` ([gazebo_setup.md](gazebo_setup.md)). In a joint carry,
the failure code `PARTNER_FAILED` (the other robot failed) is a temporary failure: both robots
try again together.
