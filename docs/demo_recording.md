# Shot list for the demonstration video

One take for each feature, in this order. Every shot is a launch command plus what to say and
what to look for on the screen. The whole list is about 25 minutes of recording; cut it to the
length of the talk (the final presentation is 15 minutes, so about 6 to 8 minutes of video and
the rest spoken).

Before you start:

```bash
cd ~/ros2-collaborative-forklift
source scripts/env.sh && colcon build --symlink-install && source install/setup.bash
scripts/check_env.sh                 # GPU, Gazebo, ROS 2: all green before recording
```

Between two shots always run `scripts/stop_sim.sh` and wait until it returns. A leftover Gazebo
or `parameter_bridge` makes the next shot fail in a way that looks like a bug in the project.

Recording: record the whole screen at 1920x1080, Gazebo on the left and RViz on the right where
both are used, and keep the terminal with the fleet log visible. The mission log lines
(`task_BOX_... assigned to ...`, `MISSION_COMPLETE: delivered 3/3`) are the proof; they belong
in the picture. Gazebo is slower than real time, so plan to speed up the long drives in the cut
(4x or 6x, like `docs/media/multi_angle_timelapse.mp4`) and keep the pickups and the placements
at normal speed.

| # | Feature | Command | What to show |
|---|---|---|---|
| 1 | The robots and the hall | `ros2 launch forklift_bringup multi_sim.launch.py world:=big gui:=true rviz:=true` | Turn the camera once around the hall: the racks with stock, the dock with the trucks, the two forklifts at their homes. Say what is different about the two robots (differential, 2.0 m lift, 500 kg against Mecanum, 0.45 m lift, 150 kg, sideways motion). |
| 2 | Sensors and localization | the same session, in RViz | The LiDAR scan, the AMCL cloud, the costmaps, the camera image with the QR code. 30 s is enough. |
| 3 | One pick and place | `ros2 launch forklift_bringup multi_sim.launch.py start_mission:=true gui:=true` | Follow one box from the staging pose: the QR reading, the alignment, the forks in the pallet, the lift, the drive, the placement, the camera verification. This is the shot that shows the skill; do not speed it up. |
| 4 | Two robots, allocation and conflicts | the same run, from above | The fleet log: the allocation line, two robots working at once, a conflict with its resolution. End on `MISSION_COMPLETE: delivered 3/3`. |
| 5 | People | `python3 scripts/person_test.py --mission default --people 3` | A person walks in front of a robot: it stops, waits or pulls over, then continues. Show the log line of the human guard. |
| 6 | Racks (two levels) | `ros2 launch forklift_bringup multi_sim.launch.py mission:=racks_pick start_mission:=true gui:=true` | The high-lift robot takes a pallet from the upper deck. Show the camera on the fork carriage while it goes up. |
| 7 | Joint carry | `ros2 launch forklift_bringup multi_sim.launch.py world:=open mission:=carry start_mission:=true gui:=true` | Both robots lift one 2.4 m load, drive in formation and place it together. Show the leader/follower log lines. |
| 8 | **Pallet handover** | `ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=big_handover start_mission:=true gui:=true` | The feature of this week. See the detailed shot below. |
| 9 | The baseline, for the comparison | `ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=big_handover_solo start_mission:=true gui:=true` | The same three pallets with one robot. Record the final line and the time; the two numbers side by side are the result slide. |
| 10 | Tests | `colcon test --cmake-args -DFORKLIFT_SIM_TESTS=OFF && colcon test-result --verbose` | Let the summary scroll by. It is the shortest shot and it answers "how do you know it works". |

## Shot 8 in detail (the handover)

```bash
ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=big_handover \
     start_mission:=true gui:=true rviz:=true
```

In a second terminal, for the picture:

```bash
ros2 topic echo /fleet/status --field tasks     # task_BOX_R_L1, task_BOX_R_L2, ... with their states
```

What to point at, in order:

1. **The problem.** Three pallets on the upper deck of row A (1.30 m) in the west; the dock
   ramps `OUT_1..OUT_3` in the east, about 20 m away. `forklift_2` cannot lift 1.30 m, and
   `forklift_1` is the slow robot.
2. **Leg 1.** `forklift_1` takes the first pallet off the upper deck and puts it on the blue
   square on the floor (`TRANSFER_1`), 3.5 m away. In the status, `task_BOX_R_L1` goes
   `ASSIGNED → PICKED_UP → DELIVERED` and `task_BOX_R_L2` goes from `PENDING` to `AVAILABLE`
   at that moment. Say why: the second leg starts only when the camera has verified the pallet
   at the station.
3. **The pipeline.** While `forklift_2` drives that pallet to the dock, `forklift_1` is already
   at the rack for the second pallet, and it uses the second station. Film this from above:
   the two robots work at the same time in different parts of the hall.
4. **The third pallet.** It uses the first station again. The coordinator holds it back until
   that station is free (the log line of the wait).
5. **The end.** `MISSION_COMPLETE: delivered 3/3 (BOX_R, BOX_S, BOX_X) in ... s`, and the list
   of the six legs with the robot that did each one. Compare the time with shot 9.

If a run fails, say so in the talk and show the failure: a run that fails is data, and the
pages name the open problems ([PROJECT_PLAN.md](PROJECT_PLAN.md),
[handover_mission_plan.md](handover_mission_plan.md)).

## Numbers for the slides

Take these from your own runs, not from this page:

```bash
python3 scripts/regress.py --mission big_handover      --world big --runs 5 --people 0
python3 scripts/regress.py --mission big_handover_solo --world big --runs 5 --people 0
```

The summary of each gives the number of runs that passed and the times; put the two medians and
the two ranges on one slide. The planner expects about 16 % less time with the handover
(300 s against 356 s), with speeds in `fleet.yaml` that are older than the current Nav2 limits,
so the measured numbers will differ from both.
