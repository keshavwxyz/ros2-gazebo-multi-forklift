# Experiments: many runs, CSV files, statistics

A single run says little. `scripts/run_experiments.py` runs a fleet mission several times in
Gazebo and keeps the results; `scripts/summarize_experiments.py` makes the statistics and a
plot. Use them for the report (success rate, mission time, placement error) and to check that a
change did not make the fleet less reliable.

## Run

```bash
source scripts/env.sh            # a clean ROS environment with this workspace (docs/gazebo_setup.md)
python3 scripts/run_experiments.py --mission racks_pick --runs 5
python3 scripts/run_experiments.py --mission default --runs 3 --out ~/results/baseline
```

| Option | Meaning |
|---|---|
| `--mission` | `default`, `racks`, `racks_pick`, `racks_east` (the variants `warehouse_mission_<name>.yaml` of `forklift_task_manager/config`), or a path to a mission file |
| `--runs` | number of runs (default 3) |
| `--timeout` | s of wall time for one run (default 600); a run that does not finish is a `TIMEOUT` row |
| `--out` | output directory (default `~/.ros/forklift_experiments/<time>_<mission>`) |
| `--gui` | show the Gazebo window |
| `--robots` | the robot ids for the distance and idle time (default `forklift_1 forklift_2`) |

The script has no `--world` option: every run uses the default world. The mission `carry` needs
`world:=open`. Use `scripts/regress.py` for it (`docs/testing.md`).

Each run: stops a running simulation, starts `multi_sim.launch.py mission:=<mission>
start_mission:=true` (headless), waits for the record of the fleet coordinator
(`~/.ros/forklift_missions/fleet_*.json`), reads the ground truth of the loads from Gazebo, stops
the simulation. After the last run, the summary is printed. A run takes 2 to 5 minutes. The files
are written after each run: if you stop the script, the results of the finished runs stay.
`run<N>.log` of the output directory has the log of each run.

## Output

* `runs.csv`: one row for each run: `mission`, `final_state`, `duration_s` (mission time in simulation
  time), `delivered` of `tasks`, `conflicts`, `wall_s` (real time), `failure`.
* `tasks.csv`: one row for each box and run: robot, `assigned_s`, `picked_s`, `delivered_s`,
  `duration_s`, `attempts`, and the **ground truth error** of the delivered box against its
  destination (`truth_error_cm`, `truth_yaw_deg`, `truth_z_m`).
* `robots.csv`: one row for each robot and run: `distance_m` (path length while the robot moves),
  `moving_s`, `stopped_s` (it has a task and stands: handling a load, waiting for a different
  robot) and `idle_s` (no task). The runner reads the heartbeats of the robots
  (`fleet/robot_status`, 2 Hz) during the run (`RobotTracker` in `experiments.py`).
* `summary.txt` and `summary.png`: the statistics and two plots (the mission time of each run,
  green if all boxes were delivered; the placement error of each box).

```bash
python3 scripts/summarize_experiments.py ~/.ros/forklift_experiments/<directory> [more directories]
```
With several directories, the rows are joined (two sessions of one mission, for example).

## What the numbers mean

* The **success rate** is the part of the runs that delivered *all* boxes. The **mission time** is
  computed from these runs only.
* The times are in the ROS time of the simulation (the real time of one run is `wall_s`).
* The ground truth is for the evaluation only: no robot uses it (the load positions that the
  robots use come from the camera and the LiDAR).
* **Distance and times of the robots** come from the heartbeats (the speed of the EKF and the AMCL
  position, 2 Hz): the distance is added only while the robot moves (above 0.05 m/s), because the
  position of a robot that stands jitters. Gaps of more than 5 s (a lost heartbeat) and jumps
  of more than 1.5 m (a correction of the localization) are not counted. The values are about
  right (a few percent), not a measurement of the wheels.

## Where the code is

* `forklift_test/experiments.py`: the analysis (rows and statistics, no ROS, with unit tests in
  `test/test_experiments.py`).
* `scripts/run_experiments.py`, `scripts/summarize_experiments.py`: the command line.
