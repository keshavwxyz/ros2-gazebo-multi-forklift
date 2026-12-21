# Multi-Forklift Coordination and Rear LiDAR

Two autonomous forklifts operate in one warehouse and do the same three-box mission (the racks and
carry missions are in [racks.md](racks.md) and [two_robot_carry.md](two_robot_carry.md)). A central
**fleet coordinator** gives the tasks to the robots and solves the conflicts. Each robot fully
controls its own navigation, perception and lift. Each forklift (also a single forklift) has a
**rear LiDAR** that guards all reverse motion.

```bash
source scripts/env.sh && source install/setup.bash
# one forklift (front + rear LiDAR):
ros2 launch forklift_bringup sim.launch.py start_mission:=true
# two forklifts + coordinator; start the fleet mission immediately, or send a goal:
ros2 launch forklift_bringup multi_sim.launch.py start_mission:=true
ros2 launch forklift_bringup multi_sim.launch.py rviz:=true
# other missions and worlds (mission: default | racks | racks_pick | racks_east | carry;
# world: default | open | columns):
ros2 launch forklift_bringup multi_sim.launch.py mission:=racks start_mission:=true
ros2 action send_goal --feedback /fleet/run forklift_interfaces/action/RunMission "{}"
ros2 topic echo /fleet/status          # tasks, owners, robots, reservations
ros2 topic echo /fleet/conflicts       # each conflict and its solution
ros2 service call /fleet/claim_task forklift_interfaces/srv/ClaimTask "{robot_id: forklift_1, box_id: BOX_B}"
```

## Architecture

```mermaid
flowchart TB
  C["fleet_coordinator<br/>task registry · allocator · reservations · conflicts"]
  subgraph R1["/forklift_1 (TF prefix forklift_1/)"]
    A1[fleet_agent] --- M1[mission_manager] --- L1[load_handler]
    M1 --- N1[Nav2 + AMCL + EKF] --- S1[rear_safety]
    P1[qr_detector]
  end
  subgraph R2["/forklift_2 (TF prefix forklift_2/)"]
    A2[fleet_agent] --- M2[mission_manager] --- L2[load_handler]
    M2 --- N2[Nav2 + AMCL + EKF] --- S2[rear_safety]
    P2[qr_detector]
  end
  A1 -- "fleet/robot_status 2 Hz" --> C
  A2 -- "fleet/robot_status 2 Hz" --> C
  C -- "mission/run · pause/resume · navigate_to_pose · backup" --> M1
  C -- "mission/run · pause/resume · navigate_to_pose · backup" --> M2
  G[(Gazebo world + loads)] --> R1 & R2
```

There is no separate copy of the code for each robot. `forklift_bringup/launch/robot.launch.py`
starts one full forklift. `sim.launch.py` uses it in the root namespace. `multi_sim.launch.py`
uses it one time for each robot in `forklift_fleet/config/fleet.yaml`. For a robot with a
namespace, the launch file writes a temporary copy of each parameter file:
* the parameters go under the namespace;
* the robot frame names get the prefix (`odom` → `forklift_1/odom`);
* absolute topics become relative.

The xacro uses `robot_name`, `frame_prefix` and `ros_namespace`. Thus each robot has its own
Gazebo sensor frame IDs, Gazebo topics and ros2_control controller manager. All the node code
uses relative topic names and a `frame_prefix` parameter. The default values are the
single-robot values.

**To add a third forklift:** add its ID and home pose to `fleet.yaml`. `multi_sim.launch.py`
then starts one more `robot.launch.py`. The allocator, the registry and the conflict checks
are written for N robots. The allocation examines all the possible plans, so its cost
increases as robots^tasks. This is satisfactory for small fleets. No other change is
necessary.

### Namespaces and TF

| Item | one robot | forklift_N |
|---|---|---|
| topics | `/scan`, `/scan_rear`, `/camera/...`, `/odometry/filtered`, ... | `/forklift_N/<same>` |
| TF frames | `odom`, `base_footprint`, `rear_lidar_link`, ... | `forklift_N/odom`, `forklift_N/base_footprint`, ... |
| map frame | `map` | `map` (shared) |
| Gazebo entity / topics | `forklift`, `/forklift/...` | `forklift_N`, `/forklift_N/...` |
| controller manager | `/controller_manager` | `/forklift_N/controller_manager` |

There is one `/tf` tree: `map → forklift_1/odom → forklift_1/base_footprint → ...` and the
same for forklift_2. Each robot has one publisher for each transform: its AMCL (map→odom), its
EKF (odom→base) and its robot_state_publisher (the other transforms, with `frame_prefix`).
Each robot has its own map_server with the same saved map (shared map, no shared mutable
state), and its own AMCL, EKF, Nav2, costmaps and perception. The namespace prefix of the
diff-drive controller is off, because the frames already have the prefix.

## Rear LiDAR

| | Front `/scan` | Rear `/scan_rear` |
|---|---|---|
| mount (base_footprint) | x 0.25, z 0.12, points to +x | x −1.19, z 0.12, points to −x (yaw π) |
| field of view | ±95°, 381 rays (0.5°) | ±90°, 181 rays (1°) |
| range / rate | 0.1–12 m, 10 Hz | 0.1–8 m, 10 Hz |
| frame | `lidar_link` | `rear_lidar_link` |

The shared description (`forklift_params.yaml`, `forklift_body.xacro`) defines the rear LiDAR
one time. Thus all the configurations have it. It uses the same Gazebo `gpu_lidar` macro as the
front LiDAR. A unit test makes sure that no ray of the rear scan touches the robot body. The
two Nav2 costmaps also use the rear scan as an observation source.

**Reverse safety (`forklift_control/rear_safety.py`)** is between twist_mux and the drive
controller. Thus it guards all the sources of reverse motion: Nav2 (also the BackUp
recoveries), the back-out, retract and alignment back-off of the load skills, and teleop.

| Zone (behind the face of the LiDAR housing at x = −1.23 m, corridor ±0.64 m) | Reverse command |
|---|---|
| ≤ 0.35 m (stop) | blocked → STOP, the reason is published |
| nearer than the stopping distance d(v) = 0.35 + 0.3·v + v²/(2·0.5) | limited to the highest safe speed → SLOW |
| < 1.2 m (warning) | limited to 0.10 m/s → WARN |
| clear | no change |

To leave STOP, the robot needs 0.10 m of added clearance (hysteresis). An obstacle in the rear
swing radius (1.35 m + 0.10) blocks a turn in position. If there is no new rear scan, the state
is FAULT, and reverse motion and turns are blocked (fail-safe). This node does not limit
forward motion. The Nav2 collision monitor guards the front. The status goes to
`safety/rear_status`.

The load handler thinks that a rear STOP during reverse motion is a *wait*, not a stall. It
stops, reports `rear_blocked`, and fails with `REAR_BLOCKED` only after 90 s. It does not
continue only because the time is nearly at its end. The coordinator sees the rear state in
each heartbeat. It thinks that "robot Y blocks robot X at the rear" is a conflict (refer to the
text below).

## Task allocation (`allocator.py`)

Inputs:
* the AMCL pose of each robot;
* its availability (heartbeat, localized, not FAULT);
* if it is busy, and where its current task ends;
* its recent failures;
* the tasks that have no robot (pickup and destination staging poses);
* the current reservations.

The allocator does not use ground truth.

The allocator examines each assignment of the free tasks to the robots, in each order (3 tasks
× 2 robots: 24 plans). The cost of each robot is the sum of these values for each of its tasks:

    route(start → pickup) + route(pickup → destination)
    + switch_penalty (3 m)       if the task is currently planned for a different robot
    + congestion_penalty (4 m)   if the other robot works at, or goes to, a place in 3.5 m
    + recovery_penalty (5 m)     × the number of failures of the robot

The start of a robot is its current position. If the robot is busy, its start is the drop-off
of its current task, and the remaining distance is added. The plan with the smallest
**makespan** (the busiest robot) wins. If two plans are equal, the plan with the smallest total
wins. The coordinator sends only the first task of each idle robot. The other tasks stay
RESERVED. The allocator makes a new plan each time that a robot becomes free. Thus one robot can
get many sequential tasks. The switch penalty gives hysteresis against small cost changes.

**Robot types (2026-11-26).** `fleet.yaml` gives each robot `speed` (m/s), `handling_time` (s for the
pickup and the placement of one task), `max_load_kg` and `max_lift_height`. A robot with a speed
converts its routes to seconds (`route / speed + handling_time`) and the penalties to seconds
(`penalty_speed` 0.8 m/s). A robot can do a task only if the mass and the fork height (platform
height + `lift_margin` 0.12 m) are in its limits. If no robot can do a task, the coordinator
holds it (`HELD`, event "cannot be done by any robot") and the mission ends as `MISSION_FAILED`
with this reason. `test_fleet_config.py` compares the limits with the robot-type overlays and the
margin with the placement height of the load handler. `speed` and `handling_time` are estimates
from the runs of 2026-11-26. For the 3-box mission, the result is the same as before (the faster
Mecanum robot takes 2 boxes, 2:1 is the best split of 3 boxes between 2 robots). The model matters
when the loads have different masses and heights.

Route length: the straight line × 1.3 (detour factor). A request to the Nav2 planner of each
robot would publish on its `plan` topic, and the conflict detector reads that topic. This is a
known limitation.

## Protocol

| Message | Direction | Mechanism | Notes |
|---|---|---|---|
| heartbeat / status | robot → coordinator | `/<id>/fleet/robot_status` (RobotStatus) 2 Hz | state, AMCL pose, speed, carrying, rear state, Nav2 path in front |
| task offer | coordinator → robot | `/<id>/mission/run` RunMission{box_ids:[box], skip_return_home} | unique assignment ID for each offer |
| accept / reject | robot → coordinator | action goal accepted / rejected | no answer in 8 s → retry (2×), then the robot is benched for 30 s, and the task is released |
| progress, completion | robot → coordinator | RunMission feedback / result + status lists | delivered only after the placement verification of the robot |
| failure | robot → coordinator | RunMission result, MISSION_FAILED | released if no load was lifted, HELD if not |
| yield / resume | coordinator → robot | `/<id>/mission/pause`, `/<id>/mission/resume` | the pause waits during pickup and placement |
| move away / back off | coordinator → robot | `/<id>/navigate_to_pose`, `/<id>/backup`, `/<id>/drive_on_heading` | back-off and reverse moves guarded by the rear LiDAR |
| conflicts | coordinator → all | `/fleet/conflicts` (ConflictEvent) | type, robots, tasks, resource, solution, wait, success |
| shared state | coordinator → all | `/fleet/status` (FleetStatus, latched) | tasks, robots, reservations |
| claims | any node → coordinator | `/fleet/claim_task` (ClaimTask) | authoritative; one grant for each box |

If the heartbeat of a robot stops for 5 s, the robot is not available:
* if the pickup did not start, the coordinator releases its task;
* if the pickup started or the box can be on the forks, the task is **HELD**. The coordinator
  does not give it automatically to a different robot.

When a robot comes back, the coordinator cancels its old mission goal before it gives it new
work.

## Task lifecycle and ownership (`registry.py`)

`AVAILABLE → RESERVED → ASSIGNED → PICKUP_IN_PROGRESS → PICKED_UP → DELIVERY_IN_PROGRESS → DELIVERED`,
and also `FAILED` (no more attempts), `HELD` (load state not known; only an operator release
moves it back to AVAILABLE) and `PENDING` (the second leg of a handover, see below).

The registry validates each transition:
* only the owner reports progress;
* a robot owns a maximum of one task;
* only the robot that has the plan for a RESERVED task can claim it;
* a task cannot go back from DELIVERED.

PICKED_UP comes only from the lift load sensing of the robot. DELIVERED comes only from its
placement verification (lift release + camera), not from a navigation result. The operational
states of the robot, from the fleet agent, are: `IDLE`, `TASK_ASSIGNED`,
`NAVIGATING_TO_PICKUP`, `PICKING`, `NAVIGATING_TO_DESTINATION`, `PLACING`, `RETURNING`,
`PAUSED`, `FAULT`.

### Two legs: the pallet handover

A box of a mission that names a transfer station (`via:`, [mission.md](mission.md)) has **two
tasks**, `task_<box>_L1` and `task_<box>_L2`. The second one starts in the state `PENDING` and
the registry opens it (`PENDING → AVAILABLE`) the moment the first one reaches DELIVERED, that
is when the camera of the first robot has verified the pallet at the station. A first leg that
ends in FAILED or HELD puts its second leg in the same state: the load never arrived, so no
robot can start there. A *retry* of the first leg (back to AVAILABLE) leaves the second one
waiting. A box counts as delivered when its **last** leg is delivered, so the fleet still
reports `delivered 3/3` for three pallets and six legs.

The allocation needs no rule of its own. A leg is a task with a pickup and a destination, and
the capabilities decide: the first leg starts on a deck at 1.30 m, which only `forklift_1` can
lift, and the second one starts on the floor, where the faster robot that is free wins on
cost. Because a PENDING leg is not planned at all, `forklift_2` is never sent to an empty
station.

Traffic at the station: a station is **one place** (one pickup and one destination at the same
pose), so it is one zone, and the usual rule (`zone_busy`) keeps the second robot away while
the first one works there. When two boxes share a station, `station_occupied()` also holds back
the first leg of the next box until the pallet that waits there has been picked up.

## Conflicts (`conflicts.py`, `coordinator_node.py`)

| Conflict | Detection (only robot estimates) | Solution |
|---|---|---|
| duplicate claim | registry | the first valid claim wins; the coordinator refuses the other claim (TASK_CLAIM event) |
| zone (pickup, shelf, home) | a robot goes to a place with a reserved zone, or a different robot holds or is in the zone; or the path of a robot leads into the zone of a robot that works there | **one decision for each pair** (arbiter, below): the robot without the priority waits (outside the zone if it has not entered); the robot with the priority goes on, it is never paused for an intruder; the coordinator sends an idle occupant to home |
| path / head-on / intersection | the two robots navigate, and the Nav2 path of one robot (next 5 m) comes in 2.2 m of the other robot or its path | priority rules → the robot that gives way pauses (and goes beside the way or out of the destination zone of the priority robot, refer to "Make way" below); it continues when the path of the priority robot does not touch its position or its route, and the robots are more than 3 m apart |
| blocked path (stationary robot) | (not a coordination conflict) | Nav2 sees the robot with the front or rear LiDAR and makes a new path around it |
| reverse motion into a different robot | the rear state of the robot is STOP during a manoeuvre, and the other robot is behind it | the robot behind gives way and goes beside the way at once (a free place at least 3.2 m from the line behind the reversing robot, `rear_points`); only if there is no free place, it goes to its wait location (home) after 8 s; the robot in reverse continues when its rear is clear |
| deadlock | the robot that gives way **stands on the path** of the priority robot, the priority robot wants to move (it navigates, it is not picking or placing) and moved less than 0.2 m in 6 s, for 8 s (`DeadlockMonitor`: a robot that waits out of the way is never a deadlock) | 1) the robot that gives way moves back 1 m (only if its rear LiDAR is clear); 2) the right of way changes one time; 3) ESCALATED (reported, no blind manoeuvre) |

Priority rules (a strict order, the first rule that differs decides; `choose_priority` in
`conflicts.py`):
0. A person (not used yet: the robots will give way to people; the person never yields).
1. The robot that picks or places (`PICKING`, `PLACING`). It cannot move when it is asked to.
2. The robot in the zone that the other robot goes to. It must go out so that the other robot
   can come in. This rule was added after a livelock in a Gazebo head-on test: the robot that
   gave way waited in the home zone of the priority robot, the zone conflict released it, and
   the next path conflict stopped it again.
3. The robot with a load, from the task lifecycle (PICKED_UP / DELIVERY_IN_PROGRESS). The
   effort-based load sensing of the lift is not used here, because it changed to true on an
   empty robot during that head-on test.
4. The robot that is already in its reserved zone.
5. The robot that reserved the zone first.
6. The robot that moves.
7. The lower robot ID.

**One decision for each pair (`PairArbiter`).** The rules give a strict order, thus a chain of
robots has no cycle (a test checks random groups). The decision of a pair is also *kept* while
the robots meet (`priority_hold`, 8 s after the last meeting; the deadlock swap overrides it).
Before this, the zone logic did not use the priority rules: a robot that held a zone and worked
there was paused when another robot only passed through the zone, and the passing robot was
paused by the zone of the first one at the same time. The coordinator broke this cyclic wait
again and again, and paused and resumed the two robots in turns every 1-3 s for up to 40 s
(racks mission, Gazebo: a pallet was placed 67 cm off its target in that time). Now, a
robot with the priority is not paused for a weaker robot. A weaker robot that stands in its zone
waits where it is, and a weaker robot whose Nav2 path leads into the zone of a robot that
works there waits **before** the zone (`gate_paths`). **Waiting is the default reaction.** If the
robot is far enough from the zone, it first tries a route around the zone (a keep-out area in its
costmaps, the next section). The same mechanism will serve a person: a person gets the first rule, the robots wait or
(later) plan around the person.

**Go around the zone, or wait (`reroute`).** A robot whose path leads into the zone of a robot that
works there does not stop at once. The coordinator gives it the zone as a **keep-out area**: it
sends a disc of points (`/<robot>/fleet/keepout`, 0.2 m grid, the size of the zone) to the fleet
agent of that robot. The agent adds them to `fleet/peer_obstacles`, the cloud that both costmaps
of the robot already use for the other robots. Nav2 plans again and, if there is a way, goes
around the zone: the robot is not paused. The coordinator judges the new plan (`reroute_verdict`):

| Verdict | When | Then |
|---|---|---|
| rerouted | the plan stays 0.3 m outside the zone | the robot goes on; the keep-out area stays while the other robot works at the zone (no flip-flop) |
| give up | no plan within `reroute_timeout` (6 s), or Nav2 does not navigate, or the robot came nearer than `reroute_stop_distance` (2.2 m, the fork length plus a margin) to the edge of the zone | the robot waits, as before (mission paused, or its home goal cancelled and sent again later) |

The distance limit is important: a robot that is looking for a route keeps driving. In the first
Gazebo test it drove on towards the zone for 9 s, stopped right behind the robot that was
placing a load, and blocked its retraction (the placement failed). A robot that is nearer than
2.2 m to the edge of the zone waits at once. A robot that stands in the zone waits at once.
`reroute: false` (fleet.yaml) switches this off. In this warehouse the robots are usually nearer
than 2.2 m when the conflict is detected, therefore most of them wait; the reroute is for longer
distances (a bigger hall) and it is the way that the robots will go around a person later.
Tested with fake robots (`test_fleet_reroute.py`: a robot goes around and is never paused;
a robot that finds no route waits and goes on later). In Gazebo it was not triggered yet in the
`racks_pick` runs (the distance limit), the fallback works.

**Make way: a robot that is in the way goes beside the way (`pullover.py`).** Two robots with long
forks (circumscribed radius 1.44 m, plus 1.2 m of costmap inflation) block each other in an
aisle. A shorter deadlock timer does not help (tried: it made it worse), a robot that stands
in the aisle blocks, and a robot that only waits in the way of another robot blocks it. The
robot that is in the way must **move out of the way**:

* `ClearanceMap` (the static map of the world, `maps/warehouse*.yaml`, the launch argument `map`
  gives it): the distance from each cell to the nearest wall, rack or column (OpenCV distance
  transform; unknown cells count as obstacles).
* `find_pullover`: a free place with at least 1.8 m of free space around it, at least 3.2 m
  from the pose and the path of the other robot (two robots with forks need about 3 m between their
  centres when they pass) and from its work zone, near the robot, and the straight way to it only
  goes away from the other robot (it never crosses its way). 1 ms of calculation.
* **The path of the other robot is its Nav2 plan plus the line to its place** (`intended_points`):
  a robot that waits or has just started has no plan, but it will drive to its place. A place on
  that line (the first version chose it) is the aisle again.

When it is used (`coordinator_node.py`):

| Situation | Reaction |
|---|---|
| The robot that gives way in a path conflict stands in the way of the priority robot (`make_way`) | it goes beside the way, the priority robot passes, then the robot continues its work from there (its pull over is stopped, `end_pullover`). A robot that is not in the way waits where it stands. |
| The robot that gives way stands in or at the edge of the destination zone of the priority robot (`clear_destination`, `body_reach` 1.4 m: its tail or forks cover the target pose) | it goes at once to a place outside the zone and beside the way. Before this change, the priority robot drove around it, found the zone occupied, and the two robots waited for each other for 34 s. |
| A robot without a task stands within 3.2 m of the way of a robot that works (its Nav2 plan, or the line to its place), `pull_over_idle` | it goes beside the way at once, before the working robot has to stop. No timer, and the working robot does not need to be stuck |
| A robot without a task stands in a zone and a robot waits for the zone | it goes beside the way at once, and the wait ends when it has left the zone (not when its task was delivered, the robots met in the shelf before) |
| A robot without a task wants to drive home, and the way home passes a working robot or its zone (`busy_robot_near`) | it waits where it is (a free place if it was in the way), the drive home would cross the way |

A robot gets a new pull-over place not more often than every 5 s (`pullover_cooldown`): a
first version sent the command 648 times and the robot never moved. A yield does not cancel a
pull over. If there is no free place (a narrow aisle: tested), the robot waits as before.
`pullover: false` switches it off. This is also the mechanism for people: the "path" is
where a person walks, the robot goes to a place that is far from it.

Result (Gazebo, headless, `scripts/run_experiments.py`, rule for an idle robot as above):
`racks_pick` (both robots work at the west rack at the same time), before: 183-266 s with
take-overs and timeouts; with the pull over, 4 of 4 runs delivered all boxes in 138.5-141.1 s
(mean 139.4, std 1.0), 2 conflicts and 2-3 pull overs per run, **no deadlock**. `racks`: 146.3 s
and 147.2 s, `racks_east` (the east rack next to the parked Mecanum robot): 130.5-138.2 s, 3 of 3,
`default`: 117.1 s (one pull over, no loss of time). An earlier version with a
"stuck" detection of the working robot: 4 of 5 runs, the failed run was a placement check
(`PLACEMENT_NOT_VERIFIED`, 15 cm / 9 deg off on SHELF_01), not traffic.

**The drive home after the last task has a limit (`home_budget`, 90 s).** The mission ended only
when all robots were home. In one `racks` run a robot lost its localization on the way home, the
other robot could not pass it, and the mission waited until the 600 s timeout although all boxes
were delivered. Now the mission is complete 90 s after the last task even if a robot is not
home (a warning names the robot). A normal drive home takes 15 to 30 s.

**The deadlock test depends on the cause, not on the age (8 s, was 40 s).** Before the pull over,
a shorter timer made racks_pick worse (210 s, 387 s and a run without a result): the robot that
gave way stood in the aisle and a deadlock was declared while it only waited. Now the robots
move out of the way, and the test is only true while the robot that gives way is on the path of a
priority robot that wants to move and cannot. In 20 Gazebo runs after the change no deadlock was
declared. The 8 s test is a last resort (the pull over solves the normal cases). The bug that
the conflict became `DEADLOCK` and `detect_conflicts` did not count it as open (a second
conflict with the opposite priority was made for the pair) is fixed: kinds `PATH`, `HEAD_ON` and
`DEADLOCK` are open conflicts. An idle robot that stands in the aisle and does not drive home
(tried alone) made things worse: 328 s, 359 s and one run without a result.

**The first plan waits for every robot (`start_grace`, 20 s).** The robots become ready one after
the other. In some `racks` runs forklift_1 was ready 2 s before forklift_2, got all three tasks
at once, and forklift_2 waited at the rack zone: 190 to 244 s instead of 146 s. The coordinator
now makes the first plan when every robot is ready (at most 20 s). `racks`, 5 of 5 runs after the
change: 144.2 to 160.8 s.

**People (`humans.py`, on: `humans` in `fleet.yaml`).** Each fleet agent finds
person-sized clusters (0.15 to 0.7 m) in its `scan_filtered` that the static map, the other
robots and the pallet places do not explain, and publishes them (`fleet/humans`). The
coordinator keeps them for 1.5 s (`HumanTracker`). A person is always the priority
(`guard_humans`): a robot whose position or path is within 2.5 m of a person stops (mission
pause, conflict type `HUMAN`) and continues 1.5 s (`human_clear_time`) after the person is away; a robot without a task
near a person pulls over away from them (`pull_over_from`). This is a layer above the safety of
the robot (the collision monitor and the LiDAR stay the last protection).
**A person and the robots: the robots get out of the way at once.** `HumanTracker` estimates the
velocity of each person and keeps a trail of the places where people walked (90 s). A robot stops
if a person is within 2.5 m of its position or its path, or if its body (with the forks) is within
1.6 m of the straight way that a walking person goes in the next 6 s (`predicted_way`). A stopped
robot that can move (not while it picks or places) goes **at once** (a pause of 1 s between two
pull overs) to a free place that is at least 2.2 m from that way and from the trail, and 3.2 m
from the other robots and their ways if there is such a place (a spot next to the other robot in
one narrow aisle jammed two robots). It does this also for a person who stands in front of it
(within 2.2 m): the person waits for the forklift and the forklift waited for the person, and
they stood for ever. It continues 1.5 s after the person is away, with a new plan from where it
is. The spot never lies within 2.2 m of a person who is seen now or was seen in the last 10 s,
whatever the reason of the pull over (a REAR_BLOCKED pull over once sent a forklift to a spot
0.6 m from a person who stood still: it stopped 0.2 m from them and both waited 180 s). A robot that
is on its way to a spot next to a person gets a new spot. The places where a person walked count
for 20 s (`human_trail`); with 90 s a roaming person covered the whole hall and there was no spot at
all. It never lies inside the zone where another robot works: with a second try that dropped the
other robot, a forklift took a spot 1 m from the alignment pose of a robot that placed a box at
SHELF_01, the alignment timed out and the mission of that robot failed.

**The swing of the forks.** A forklift that turns on the spot beside a person who stands still swings
its forks (1.45 m + the person) into them: two runs in four came within 0.2 m. A person within
`human_swing` (1.8 m) of a robot: the robot does not turn on the spot. It cancels a pull over,
backs up 1.0 m straight (`human_backup`, the rear LiDAR guards it, once for each meeting) and goes
to a free place after that. A robot does not drive home or park while a person is, or was in the
last 20 s, within 2.6 m of its home (the front LiDAR does not see a person at its side); the mission
does not wait for that. After an escalated or a repeated deadlock the robot that gives way goes to
a free place away from the robot with the priority (`separate`).

**Patience (2026-12-13).** With 3 people in the big hall, a robot that backed up or pulled over for
each person who walked past (6 pull overs of one robot in 90 s) drove away from its goal, turned and
came back when the person was long gone. A robot still stops at once, but it pulls over or backs up
only if the person stays near it for `human_patience` (4 s); a pull over for a person goes at most
`human_pullover_max` (8 m) away.

**Limits.** (1) A person who walks across the lane of a robot for ever stops it for ever (a test
with a short line across a lane: a robot waited 56 s). People stop and walk away; the test person
rests 1 to 3 s at each goal. (2) A person who rests where a robot must work (a rack, a
pickup) holds the work. (3) A robot that picks or places cannot move: the person waits. (4) A person
who comes round a corner at a short distance is reached by the collision monitor, not by this
layer. (5) The front LiDAR does not see a person at the side or behind. (6) A bag or a barrel of
the size of a person is a person for it. Unit tests: `test_humans.py`.

**The person in the tests (`scripts/person_walker.py`, `person_roamer.py`, `person_test.py`).**
Gazebo actors (the animated walking people of Fuel) were tried and dropped: the LiDAR of Gazebo
senses what is rendered, and it does not see an actor; an actor cannot be stopped, moved from
outside (it jumps back) or replaced in a running simulation (the window froze); a cylinder next
to it did not stay with it. The test person is one static model, a block figure (boxes: legs,
trunk, arms, head), that the LiDAR senses and the viewer sees, moved at 20 Hz with the pose
service (`ros_gz_bridge`). Two walkers (`person_test.py` and `regress.py` use the roamer unless
`--walker person_walker.py` is given):
- `person_walker.py` walks to and fro on a line (-7, 0.8) - (6, 0.8) and rests 2 s at the ends.
- `person_roamer.py` (the better test) picks a random goal on the map (at least 5 m away, free in
  the static map, 0.9 m of clearance, not at a pallet place or a rack) and walks a route that an A*
  search plans on the grid of the map (0.25 m cells, a wall margin of 0.6 m, a straight-line
  shortcut). It rests 1 to 3 s at a goal. It checks the next 1.6 m of its route against the real
  outline of the forklifts (body, mast, forks): it stops 0.7 m from an outline, waits 3 s, plans a
  new route around the forklifts, and after 15 s of waiting it takes another goal. If a forklift
  comes closer than 0.7 m it steps away from it (the direction that makes the distance longest),
  then plans again (before this, a person inside the keep-out zone of a forklift waited 180 s,
  because no route existed from there). It never walks through a forklift. `--seed N` makes the
  goals repeatable (the timing of a run is not). It walks at 1.0 m/s (`--speed`). `person_test.py` and
`regress.py` start 3 people by default (`--people N`; each has its own model, its own goals and its
own CSV `person_2.csv`, ...; the numbers of the report are those of all people together). It reads the map and the places of the world it
is started in (`--world`, `--mission-file`; `person_test.py` passes both), so it roams the
whole hall of any world, also the aisles between the racks of the big hall.

`python3 scripts/person_test.py --mission <name> [--walker person_roamer.py
--walker-args=--seed=3]` runs the fleet and the person in Gazebo without a window and prints the
shortest distance from the centre of the person to the outline of a forklift, near misses
(< 0.5 m), the time of touching (< 0.25 m, the radius of the person), seconds that a forklift
turned on the spot, the reactions of the coordinator and the result of the mission (`RESULT: PASS`
if the person never touched a forklift and the mission ended). `--walker-args=--ghost` runs the
same without a person (only the log): a baseline.

**Results.** Without a person: `default` 118 s, `racks_pick` 140 s (4 of 4 runs: 140 to 141 s, no
localization loss, no stall), `racks_east` 133 s. With the roaming person (the last version, one
run for each seed; times in s):

| mission | seed 1 | seed 2 | seed 3 | seed 4 | touching |
|---|---|---|---|---|---|
| `racks_pick` | 157 | 242 | 185 | 164 | 0.0 s in 4 of 4 |
| `racks_east` | 265 | 3 boxes at about 265, mission record after the time limit | - | - | 0.0 s in 2 of 2 |
| `default` | 152 | 128 | - | - | 0.0 s in 2 of 2 |

The closest a forklift outline came to the centre of the person: 0.44 to 0.82 m. The person costs
10 to 100 % of the time of a mission, and the spread between two runs of the same seed is large
(`racks_pick` seed 2: 148 s and 242 s). Findings of this series:
- A REAR_BLOCKED pull over sent a forklift to a spot 0.6 m from a person who stood still: the
  person was 0.2 m from the fork tips for 180 s. Every pull over now keeps away from people, and a
  pull over to a spot next to a person is replaced.
- `HumanTracker.trail()` cut its own history (the 20 s query of `person_near_home` deleted the 90 s
  memory). It does not any more; the places where a person walked count for 20 s (`human_trail`),
  because with 90 s a roaming person covered the hall and 17 pull overs found no spot.
- A forklift with a load that pulled over for a person who walked across its way turned about 180
  degrees with the load, the pull over ended when the person was away, and the forklift stood
  in front of a column in the middle of the hall: Nav2 did not get it out for 140 to 200 s
  (`racks_pick` seeds 1 and 3, 3 of 8 runs in two versions). A robot with a load now only stops
  for a person who walks across its way; it pulls over only for a person who stands within 2.2 m
  of it. Seed 3 did not finish in two runs before, and finished (185 s) after.
- `racks_east` seed 5 (236 s): forklift_2 moved a little at the start (0.4 m, 0.6 rad), then stood for
  130 s. AMCL updates its particles only when the robot moves, so the cloud stayed wide (variance of y
  0.239 m^2, the limit of LOCALIZE is 0.05), LOCALIZE failed three times, the robot was benched and
  forklift_1 did its box. The fleet agent now asks AMCL for an update without motion each second
  while the robot stands and the variance is above 0.04 m^2 (`request_nomotion_update`,
  `needs_nomotion_update`). This is **not yet verified in a run that had the failure**: the next
  seeds (7 and 8, 167 and 181 s) did not show it, and the simulator stopped working before more
  runs (see below).
- A forklift needs about 3 to 4 s to turn on the spot without a person (the fine alignment before a
  pickup or a placement); the part of the person is small.

Second series after the fixes (seeds 4 to 7, one run each, the simulator working again):

| mission | seed 4 | seed 5 | seed 6 | seed 7 | touching |
|---|---|---|---|---|---|
| `racks_pick` | 166 | 129 | 181 (see below) | 168 | 0.0 s in 3 of 4; 0.1 s in seed 6 |
| `default` | 122 | 134 | 137 | 130 | 0.0 s in 4 of 4 |
| `racks_east` | 148 | 170 | 278 | about 330 | 0.0 s in 4 of 4 |

- The 0.1 s of touching (`racks_pick` seed 6) was in the first second of the run: the test person
  appeared 0.18 m from forklift_2, which already drove through the hall. A test fault, not a fault
  of the coordinator. The roamer now waits for the positions of both robots and appears at least
  4 m from them.
- `racks_east` seed 5 (170 s, before 236 s with a benched robot) ran without a LOCALIZE failure. A
  "not localized" message of one to two seconds while a robot drove (seeds 7 and 5) did not bench
  anybody. The AMCL fix is therefore not disproved, but also not proved: the failure itself did
  not come again.
- `racks_east` seeds 6 and 7 were slow for one reason: forklift_1, with the box for the east rack,
  stood 100 to 130 s in the middle of the hall (seed 6 at (-1.6, -1.47), 1.47 m from the column at
  (-1.5, 0); seed 7 at (-2.19, 1.52)) with `rear_safety` reporting "obstacle inside the rear swing
  radius: rotation blocked": the robot had to turn in place for the next part of its path and the
  rear safety did not allow it. Each stop for a person cancels the Nav2 goal and starts a new one
  (9 times in 100 s in seed 6), which restarts the progress check (15 s) of Nav2, so its recovery
  came late (seed 6: "Failed to make progress" only after the person was far away). Without the
  person this pose did not appear in 4 of 4 baseline runs. No contact, but 2 of 4 runs of this
  mission took more than twice as long.

Third series (a robot with a load no longer backs up for a person, it stays stopped): `racks_east`
seeds 6, 7, 8: 167, 182, 287 s; `racks_pick` seeds 6, 7: 137, 190 s; touching 0.0 s in 5 of 5. The
two seeds that had stalled before (6: 278 s and a time-out, 7: about 330 s) finished in 167 and
182 s, but this is two runs, and the same seed gave 161 s and 330 s in two runs of the same code
(seed 7), so the spread is large. Seed 8 stalled 100 s without any backup. All four stalls seen
(`racks_east` seeds 6 twice, 7 and 8) were 1.47 to 1.67 m from the hall column at (-1.5, 0):
a forklift with a load sweeps a circle of about 1.6 to 1.7 m when it turns on the spot, and
the column inside that circle blocks the turn (Nav2 "collision ahead" or `rear_safety`).

Not solved: the false person of `racks_east` seed 9 (below), and `racks_east` is still slower with a
person (153 to 210 s against 133 s). Each setting was run a few times; this is not a statistic.

Fourth series (the rule "no room to turn", see below; `racks_east` seeds 6 to 12, `default` 4 and 5,
`racks_pick` 6 and 7): `racks_east` 160, 195, 153, a failure (seed 9, see below), then 210, 185,
168, 175 s (seed 9 again: 210 s); `default` 134, 138 s; `racks_pick` 136, 165 s; touching 0.0 s in
all. No run took longer than 210 s except the failure. The rule fired twice in 12 runs
(forklift_1 at (2.2, -1.2) and at (2.7, -0.8), both next to the column at (1.5, 0): it went
forward 1.2 and 1.0 m and drove on); it did not fire in the `default` runs.

**No room to turn (`free_turning_space`).** A forklift with a load sweeps a circle of 1.6 to 1.7 m when
it turns on the spot. Where the static map has less than `turn_clear` (1.7 m) of free space around
the robot (next to a column, a rack, a wall), Nav2 does not allow the turn and the robot stands
(four stalls of 100 to 270 s, all 1.5 to 1.7 m from the column in the hall). The pauses for a person
made it worse: each pause cancels the Nav2 goal and with it the progress check of Nav2, so its own
recovery never came. The rule has a cause, not a timer on the position: a robot that navigates
(not a robot that picks, places or waits) counts the seconds in which it does not move (0.25 m or
0.5 rad; `StallTimer`); the time of the pauses does not count and does not reset the count. After
`escape_after` (8 s) at a pose with less than `turn_clear` of free space (`escape_move`, from the
`ClearanceMap`) the robot is paused, drives straight (forward with `drive_on_heading`, back with
`backup`, at `escape_speed` 0.2 m/s) to the nearest place on its heading that has room (at most
`escape_max` 3.0 m, the way must be free in the map, backward only with a clear rear), and
continues. It does nothing if a person is within `human_swing`. A robot with a load does not
back up for a person any more (it stays stopped): with 2.7 m of length it backed into the pocket
between the west rack and the column and stood there for 270 s.

**A false person (`racks_east` seed 9, one run, time-out).** Both robots were paused for 300 s: forklift_1
"stopped for a person" at (4.2, 4.4) about every 3 s (36 times), while the person was in
another part of the hall (the log of the person never has a point within 0.6 m of that place).
Each time the cluster was gone after 1.5 s, the robot continued, and the next scan found it
again. The same seed did not show it a second time (210 s), nor did the other runs of this series. The origin is
not known; `fleet_agent` now logs the place of each cluster and the pose of the robot that saw it
(`person-sized cluster at ... seen from ...`, one line per 5 s) to find it in the next case.

Switched off, because it did not help in Gazebo: a pull-over spot that avoids a turn
(`pullover_turn_cost`, 0 = off).

**Places at one position are one zone (`build_zones`).** The lower and the upper deck of a rack
have the same staging pose. Their zones had different ids, thus two robots could work at the
two decks and drive to the same staging pose at the same time. Now a place at the position of an
earlier place (0.5 m) gets the id of that place.

**A task waits while a different robot works at its zone (`zone_busy`).** The coordinator does not
give a task to a robot if a task of a different robot still needs the zone of its pickup or its
destination (a task needs both zones before the pickup, only the destination after it). The
task stays planned and starts when the zone is free. The robots that work at places of their own
(the three shelves and the three floor pickups) never wait, thus the baseline mission is
unchanged (117 s, 0 conflicts). This avoids the meeting in front of the rack instead of settling
it: in the racks mission, two robots with a load drove to the staging pose of one rack, the one
followed the other closely (rear-blocked conflicts for 45 s), and in one run a pallet fell to
the floor.

**The rear-blocked conflict uses the same decision.** The reversing robot gives way only if it
has the priority in the pair (before this, it always had, and a path conflict that gave the
priority to the other robot a moment before made the two decisions work against each other).

**The forks of the other robots in the costmaps.** The fork tines are below the two LiDAR scan
planes. Thus a robot sees a different robot only by its chassis, 1.4 m behind the fork tips of
that robot. In the same head-on test, the robots met fork tip to fork tip. Now each fleet agent
publishes `fleet/peer_obstacles` (PointCloud2, map frame, 5 Hz). It contains points in the
outline of each *other* robot (body and tines, +0.10 m, longer to the front by speed × 0.5 s),
at the pose from the heartbeat of that robot. When the fleet agent operates, `robot.launch.py`
adds this topic to the obstacle layers of the two costmaps. Thus the costmaps inflate it like
all obstacles. It only marks obstacles: after the other robot moves, the LiDAR rays of the
robot clear the old points. The single-robot configuration has no change.

Each reservation has its owner, grant time, expiry (20 s, renewed each cycle while necessary)
and direction. Thus a robot that is not available can block a zone for a maximum of 20 s. Its
last known pose is still occupied.

## Results

All the values come from Gazebo runs. Only the test observers use ground truth. The values of the
tables below come from the full suite of 2026-10-29 (489 tests, all passed) unless a line says
different. The latest full run is the one of 2026-12-07 (714 tests of the Gazebo suite). In that
run all the Gazebo tests passed except `test_sim_fleet_conflicts`, which showed two problems
(refer to "Conflicts" below). Both are solved. [testing.md](testing.md) has the details of both
runs.

**One forklift: baseline (791608e, no rear LiDAR) and updated version.** Same mission, same
metrics observer (robot body against the map while Nav2 is active):

| | Baseline | Updated (rear LiDAR) |
|---|---|---|
| result | COMPLETE 3/3 | COMPLETE 3/3 |
| mission time | 581 s sim / 603 s wall | 578 s sim / 595 s wall |
| path length | 59.4 m | 59.7 m |
| Nav2 goals successful | 7/7 | 7/8 (one retry) |
| body–map overlap samples | 0 | 0 |
| rear-safety stops | n/a | 0 |
| placement error (A / B / C) | 5.5 / 3.4 / 5.4 cm | 4.1 / 5.5 / 4.2 cm |

`test_sim_mission` (suite of 2026-10-29, updated): 3/3, 3.8 / 4.5 / 4.1 cm, home in 2.5 cm.

**Rear LiDAR (`test_sim_rear_safety`, 6 tests, suite of 2026-10-29).** 10.0 Hz, 181 rays, frame `rear_lidar_link`. In
reverse toward an obstacle, the robot stopped after 0.57 m with a 0.43 m gap (STOP at 0.35 m).
Forward motion was still possible. The reverse motion continued after the removal of the
obstacle.

**Two forklifts (`test_sim_fleet`, suite of 2026-10-29).** MISSION_COMPLETE 3/3 in 378 s sim (631 s
wall). forklift_1: BOX_A; forklift_2: BOX_C, then BOX_B. Each box had one owner at all times.
0 conflicts (the allocation kept the robots apart), 0 robot-overlap samples. Ground truth:
placements 4.7 / 5.3 / 5.2 cm, no load faster than 0.48 m/s (no teleport). The mission time is
32 % less than with one forklift (378 s against 578 s sim). A manual run gave 387 s,
1.9 / 6.6 / 2.2 cm.

**Conflicts (`test_sim_fleet_conflicts`, suite of 2026-10-29).**
* Rear to rear: the two rear LiDARs stopped their robots (STOP). The gap between the rear faces
  was 0.34 m. The rear values were 0.32 / 0.33 m.
* Head-on on the center line of the hall: 3 HEAD_ON conflicts, each RESOLVED in 1 s (forklift_2
  gave way, forklift_1 went past). The two robots were at home in 43 s. 0 overlap samples (the
  outline includes the forks) during the positioning and the fleet run. Before the
  zone-clearing rule and the peer outlines, the same scenario had a livelock for more than
  10 min, and the robots possibly touched fork tip to fork tip.
* Suite of 2026-12-07: this test found two problems. (1) The test outline of a robot was a box of
  |y| <= 0.61 m over the whole length, and it reported contact when the robots passed 5 to 12 cm
  from each other. The outline now comes from the real model (chassis, wheels, mast, fork tines);
  after that, 0 overlap samples in 4 of 4 runs. (2) In 1 of 4 runs a head-on meeting at the east
  end of the hall ended with forklift_1 not at home: it gave way and stood at the edge of the
  home zone of forklift_2, where its tail covered the target pose (a cyclic wait of 34 s). The
  rule `clear_destination` (`body_reach` 1.4 m, refer to "Make way") solved it: 6 of 6 runs pass,
  5 of them in 23 s and one, with a pull over, in 41 s.

**Fake-robot scenarios (`test_fleet_coordinator`, 7 scenarios):** duplicate claim, robot loss with
release and with HELD, ack timeout and benching, zone wait, path yield and resume, deadlock
recovery, rear-blocked handling.

**Home parking accuracy (suite of 2026-10-29, ground truth against the fleet home poses):**

| | true pose against home | estimate of the robot against truth |
|---|---|---|
| forklift_1 (−6, 0, 0°) | 3.0 cm / 2.4° | 10.3 cm / 7.7° |
| forklift_2 (5, 0, 180°) | 7.6 cm / 2.6° | 1.6 cm / 0.4° |

Nav2 parks the robot in 8 cm / 3.4° of home, by the *estimate* of the robot (goal tolerance).
The visible offset at home is this tolerance and the AMCL error. A yaw of 2.5° moves the fork
tips ≈ 6 cm to the side. The home area has few features (the scan does not constrain x well
there, refer to `lifecycle_starter.py`). After parking, the estimate of forklift_1 had an error
of 10 cm / 7.7°. Before, the coordinator ignored failed home goals in 0.6 m of home. Now it
tries them again (home_tolerance 0.25 m, 3 attempts).

**Failures during development (two robots), all with solutions:** LIFT_FAILED (lift locked on
its lower stop); the mission of a robot started automatically; DDS discovery misses (a robot
never available, QR topic missed, AMCL did not publish map→odom); INSERTION_BLOCKED (mast
margin approximately 1 cm); navigation retries against an old map→odom; head-on livelock and
fork contact.

## Limitations

* The route costs are straight-line estimates, not Nav2 plans.
* The path conflicts use the paths in front and the robot poses, with no time or speed
  profiles. In open areas this is conservative: sometimes it stops a robot that could go past
  safely.
* The zones are circles around places. There are no lane graphs or aisle graphs. The warehouse
  is one open hall, so aisle reservations were not necessary. The path-conflict rules control
  the head-on meetings in the hall.
* The robots do not see each other in their costmaps out of LiDAR range. The only shared
  obstacle data are the outlines of the other robots (`fleet/peer_obstacles`, from the heartbeats)
  and the keep-out areas of the coordinator. There is no shared obstacle map.
* The recovery from HELD needs an operator. No automatic check of the load occurs.
* AMCL in an area with few features (up to 10 cm / 7.7° estimate error measured) and the
  8 cm / 3.4° goal tolerance limit the home parking accuracy. A smaller tolerance alone cannot
  solve this. A marker at the home positions can solve it.
* DDS discovery misses and rclpy "Unable to convert call argument" take errors occur at
  intervals in the two-robot graph of approximately 70 nodes (Fast DDS). The system decreases
  their effect (subscribe again, AMCL cycling, resilient spin loops), but the cause is not
  known. CycloneDDS crashed 16–17 times for each bringup, so it is not usable here.
* Tested only with two robots. Only fake robots tested the rear-blocked-by-robot coordination
  path.
* **The fork tines are below the LiDAR scan plane.** Lowered tines are at z 0.03–0.07 m, below
  the 0.12 m plane of the two scanners. Thus when a forklift comes *forks first*, the other
  robot sees its chassis face, 1.4 m behind its fork tips. Nav2 now gets the outlines of the
  other robots from their heartbeats (refer to the text above), but this needs communication
  and localization. The rear-safety filter uses only sensors. It would not stop a robot that
  reverses onto the forks of a different robot, or onto the forks of a vehicle that is not in
  the fleet. A real installation needs a rear sensor at a lower position or fork-tip detection.
