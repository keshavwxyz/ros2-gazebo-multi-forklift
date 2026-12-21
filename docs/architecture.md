# Architecture

> Status: All the packages in the table below are complete and have tests. For the
> implementation plan, refer to [system_design.md](system_design.md).

## Layers

The system has layers. **All the layers above the adapter line are independent of the
simulator.** To use a different simulator, replace only the bottom layer and the ros2_control
hardware plugin.

```mermaid
flowchart TB
  subgraph Mission["Mission layer"]
    FLEET["forklift_fleet<br/>coordinator + one fleet_agent for each robot"]
    TM["forklift_task_manager<br/>state machine + mission record"]
  end
  subgraph Skills["Skill layer"]
    NAV["forklift_navigation<br/>Nav2: planner, RPP (MPPI for Mecanum), costmaps, BT"]
    APP["forklift_control/load_handler<br/>PickupLoad / PlaceLoad: camera-guided fork insertion"]
    LIFT["forklift_control/lift_controller<br/>SetForkHeight action, load sensing"]
    PER["forklift_perception<br/>QR detect, decode, validate, solvePnP"]
  end
  subgraph Est["Estimation layer"]
    LOC["forklift_localization<br/>EKF (odom→base), AMCL / slam_toolbox (map→odom)"]
  end
  subgraph HW["Hardware abstraction"]
    MUX["twist_mux<br/>estop > teleop > approach > nav"]
    RS["forklift_control/rear_safety<br/>rear LiDAR guard for reverse motion"]
    RC["ros2_control<br/>diff_drive_controller (Mecanum: mecanum_drive_controller),<br/>lift trajectory controller, joint_state_broadcaster"]
    DESC["forklift_description<br/>URDF/xacro + robot_state_publisher"]
  end
  subgraph Adapter["Simulator adapter (replaceable)"]
    GZ["forklift_simulation<br/>Gazebo Harmonic world, ros_gz_bridge,<br/>gz_ros2_control"]
    OTHER["Other simulator adapter (not done)<br/>ROS 2 bridge"]
    MOCK["mock_components<br/>(CI, no simulator)"]
  end

  FLEET -->|/mission/run action| TM
  TM -->|NavigateToPose action| NAV
  TM -->|PickupLoad / PlaceLoad actions| APP
  TM -->|SetForkHeight action| LIFT
  APP -->|SetForkHeight action| LIFT
  PER -->|/perception/qr_detections| TM
  PER -->|/perception/qr_detections| APP
  NAV -->|/cmd_vel/nav| MUX
  APP -->|/cmd_vel/approach| MUX
  MUX --> RS
  RS --> RC
  LIFT -->|bounded trajectory, lift velocity| RC
  RC -->|/joint_states, wheel odom| LOC
  RC --> DESC
  LOC -->|TF map→odom→base_footprint| NAV
  GZ -. "/scan /camera/* /imu/data /clock" .-> PER
  GZ -. sensors .-> LOC
  GZ -. "/scan_rear" .-> RS
  GZ --- RC
  OTHER -. same topic contract .- RC
  MOCK --- RC
```

With two forklifts, each robot runs the full stack in its own namespace. The fleet coordinator
gives the tasks to the `mission_manager` of each robot. The two robots can also carry one
2.4 m load together (`world:=open mission:=carry`). They use `/fleet/joint_sync` for the sync
points. For the details, refer to [multi_robot_coordination.md](multi_robot_coordination.md) and
[two_robot_carry.md](two_robot_carry.md).

## Packages

| Package | Function | Specific to the simulator? |
|---|---|---|
| `forklift_interfaces` | Messages, services and actions (for example `QrDetection`, `ForkState`, `MissionStatus`, `SafetyStatus`, `SetForkHeight`, `PickupLoad`, `PlaceLoad`, `RunMission`, and the fleet types `RobotStatus`, `FleetStatus`, `ConflictEvent`, `ClaimTask`) | No |
| `forklift_description` | Parametric xacro, sensor frames, `<ros2_control>` block with a selectable backend, and the robot types (`standard`, `high_lift`, `mecanum`) as parameter overlays | Only the `sim_backend` include |
| `forklift_simulation` | Gazebo worlds (`default`, `open`, `columns`), robot plugins, sensor models, bridge YAML, spawn launch, QR load models | **Yes** (this is the Gazebo adapter) |
| `forklift_control` | Controller YAML (differential and Mecanum), twist_mux, rear-LiDAR reverse safety, lift action server, load sensing, `load_handler` pickup and place skills | No |
| `forklift_localization` | EKF configuration. The SLAM and AMCL configurations are in `forklift_navigation`. | No |
| `forklift_navigation` | Nav2 parameters, SLAM and AMCL configuration, saved maps (one for each world), footprint manager, scan self-filter, lifecycle starter | No |
| `forklift_perception` | QR detection, decoding, PnP pose, `qr_detector` node. The asset generator uses its QR encoder. | No |
| `forklift_task_manager` | Pure-Python state machine, ROS node (`mission_manager`), mission configuration and its variants (the single source of truth), joint-carry logic (`joint_carry.py`, `joint_sync.py`) | No |
| `forklift_fleet` | Multi-forklift coordinator: task registry, cost-based allocation (also for one joint load), reservations, conflict resolution, pull-over, person layer (`humans.py`). One `fleet_agent` heartbeat for each robot. | No |
| `forklift_bringup` | `robot.launch.py` (one forklift, any namespace), `sim.launch.py` (one forklift), `multi_sim.launch.py` (two forklifts and the coordinator; arguments `world:=` (`default`, `open`, `columns`) and `mission:=` (`default`, `racks`, `carry`, ...)), `sandbox.launch.py` (one forklift, no mission), `mock.launch.py` (no simulator) | It selects the adapter |
| `forklift_test` | Mock-hardware tests and Gazebo tests (sensors, TF, motion, lift, perception, navigation, pickup and place, mission, rear safety, fleet), and the rules of `scripts/regress.py` (`regression.py`) | Tier-3 tests need Gazebo |

## Interfaces between the layers

| Topic / action | Type | Publisher | Subscriber |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | simulator adapter | all (`use_sim_time`) |
| `/scan` | `sensor_msgs/LaserScan` | adapter | `scan_footprint_filter`, `load_handler` |
| `/scan_filtered` | `sensor_msgs/LaserScan` | `scan_footprint_filter` | SLAM/AMCL, costmaps, collision monitor, `fleet_agent` (person detection) |
| `/scan_rear` | `sensor_msgs/LaserScan` | adapter | `rear_safety`, costmaps |
| `/camera/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | adapter | perception |
| `/imu/data` | `sensor_msgs/Imu` | adapter | EKF |
| `/joint_states` | `sensor_msgs/JointState` | joint_state_broadcaster | robot_state_publisher, lift controller |
| `/forklift_base_controller/odom` | `nav_msgs/Odometry` | diff_drive_controller (Mecanum: `/forklift_base_controller/odometry`) | EKF |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF | Nav2, task manager, `load_handler`, `fleet_agent` |
| `/cmd_vel/{nav,approach,teleop}` | `geometry_msgs/TwistStamped` | Nav2 / `load_handler` (and the follower in a joint carry) / teleop | twist_mux |
| `/estop` | `std_msgs/Bool` | operator, tests | twist_mux (lock), task manager |
| `/cmd_vel/safety_in` | `geometry_msgs/TwistStamped` | twist_mux | `rear_safety` |
| `/forklift_base_controller/cmd_vel` | `geometry_msgs/TwistStamped` | `rear_safety` | diff_drive_controller (Mecanum: `/forklift_base_controller/reference`) |
| `/perception/qr_detections` | `forklift_interfaces/QrDetectionArray` | perception | task manager, `load_handler` |
| `/fork/state` | `forklift_interfaces/ForkState` | lift controller | task manager |
| `/fork/set_height` | `forklift_interfaces/action/SetForkHeight` | lift controller | task manager |
| `/mission/status` | `forklift_interfaces/MissionStatus` | task manager | operator, tests |
| `/mission/run` | `forklift_interfaces/action/RunMission` | task manager | operator |
| `/mission/{pause,resume}` | `std_srvs/Trigger` | task manager | operator, fleet coordinator |
| `/handling/{pickup,place}` | `forklift_interfaces/action/{PickupLoad,PlaceLoad}` | `load_handler` | task manager |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 | task manager, `load_handler`, fleet coordinator |
| `/fleet/run` | `forklift_interfaces/action/RunMission` | fleet coordinator | operator |
| `/fleet/{status,conflicts}`, `/fleet/claim_task` | `FleetStatus`, `ConflictEvent`, `ClaimTask` | fleet coordinator | operator, tests |
| `/fleet/joint_sync` | `std_msgs/String` | `mission_manager`, `load_handler` (joint carry) | the same nodes of the partner robot |
| `/ground_truth/odom`, `/ground_truth/loads/<load>` | `nav_msgs/Odometry`, `geometry_msgs/PoseStamped` | Gazebo adapter | **only the evaluation tests and scripts** |

With two forklifts, each robot runs in the namespace of its name (`/forklift_1/scan`, `/forklift_2/mission/run`, ...). Only `/clock` and the `/fleet/...` names stay global. For the verified topic table with QoS and rates, refer to [sensor_setup.md](sensor_setup.md).

## Main rules
1. **Use perception, not ground truth.** The box identity comes only from the decoded camera
   pixels. Only the evaluation tests and scripts use ground truth. A guard test
   (`test_no_simulator_shortcuts`) checks this for the autonomy code.
2. **Each result must have evidence.** The lift effort and the perception data show that a
   pickup or a placement is correct. A sent command is not evidence.
3. **Each TF edge has one publisher.** Refer to [coordinate_frames.md](coordinate_frames.md).
4. **The mission comes from data.** One validated YAML file contains the boxes, the pickup
   poses and the destinations. A variant file (`warehouse_mission_<name>.yaml`, for example
   `carry`) extends it.
5. **Tests operate without a simulator when possible** (`sim_backend:=mock`). If a test needs
   a simulator and the simulator is not available, CMake does not register the test and prints
   a warning ("NOT EXECUTED").
