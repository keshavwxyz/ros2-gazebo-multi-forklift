"""
Gazebo bringup for two forklifts.

  ros2 launch forklift_bringup multi_sim.launch.py                    # robots + coordinator
  ros2 launch forklift_bringup multi_sim.launch.py start_mission:=true
  ros2 action send_goal /fleet/run forklift_interfaces/action/RunMission "{}"

This bringup starts:
  - One shared world with the QR-labelled loads.
  - One robot.launch.py instance for each robot in forklift_fleet/config/fleet.yaml
    (namespace, TF prefix, and spawn pose, which is also the home pose). Each robot has
    its own controllers, rear safety, EKF, AMCL, Nav2, perception, load-handling skills,
    mission manager and fleet agent.
  - One fleet coordinator.
"""

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def share(pkg, *path):
    return os.path.join(get_package_share_directory(pkg), *path)


def include(pkg, launch_file, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share(pkg, 'launch', launch_file)),
        launch_arguments={k: v if not isinstance(v, str) else v for k, v in args.items()}
        .items())


def mission_file(context):
    """Set FORKLIFT_MISSION_FILE for all nodes of this launch (mission:=racks or a file path)."""
    name = LaunchConfiguration('mission').perform(context)
    if name in ('', 'default'):
        return []
    path = (name if os.path.sep in name or name.endswith('.yaml')
            else share('forklift_task_manager', 'config', f'warehouse_mission_{name}.yaml'))
    if not os.path.isfile(path):
        raise RuntimeError(f'mission:={name}: file {path} does not exist')
    return [SetEnvironmentVariable('FORKLIFT_MISSION_FILE', path)]


def world_files(context):
    """
    Return (world sdf, map yaml) of world:=<name> (docs/adding_places_and_maps.md).

    `default` is worlds/warehouse.sdf with maps/warehouse.yaml; any other name is
    worlds/warehouse_<name>.sdf with maps/warehouse_<name>.yaml (`open` is the two-robot carry).
    """
    name = LaunchConfiguration('world').perform(context)
    # The include of gazebo.launch.py replaces `world` by the path of the sdf in this context.
    found = re.fullmatch(r'warehouse(?:_(\w+))?\.sdf', os.path.basename(name))
    if found:
        name = found.group(1) or 'default'
    suffix = '' if name == 'default' else f'_{name}'
    files = (share('forklift_simulation', 'worlds', f'warehouse{suffix}.sdf'),
             share('forklift_navigation', 'maps', f'warehouse{suffix}.yaml'))
    for path in files:
        if not os.path.isfile(path):
            raise RuntimeError(f'world:={name}: {path} does not exist (a world needs '
                               f'warehouse{suffix}.sdf and warehouse{suffix}.yaml, built with '
                               'colcon build)')
    return files


def gazebo(context):
    world, _ = world_files(context)
    return [include('forklift_simulation', 'gazebo.launch.py', gui=LaunchConfiguration('gui'),
                    spawn_robot='false', world=world)]


def robots(context):
    _, map_yaml = world_files(context)
    fleet_file = share('forklift_fleet', 'config', 'fleet.yaml')
    with open(fleet_file, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)['fleet_coordinator']['ros__parameters']
    actions = []
    override = LaunchConfiguration('robot_types').perform(context)
    for rid in cfg['robots']:
        x, y, yaw = cfg[f'home.{rid}'] if f'home.{rid}' in cfg else cfg['home'][rid]
        # Give each robot.launch.py argument explicitly. Included launch files get the
        # configurations of the parent. Here, start_mission:=true must start the *fleet*
        # mission. It must not start the mission manager of each robot.
        actions.append(include('forklift_bringup', 'robot.launch.py', namespace=rid,
                               x=str(x), y=str(y), yaw=str(yaw), mode='navigation',
                               robot_type=(cfg.get(f'robot_type.{rid}', 'standard')
                                           if override == 'fleet' else override),
                               perception=LaunchConfiguration('perception'),
                               mission_manager='true', start_mission='false',
                               fleet_agent='true', map=map_yaml,
                               fleet_peers=','.join(p for p in cfg['robots'] if p != rid)))
    actions.append(Node(
        package='forklift_fleet', executable='fleet_coordinator', output='screen',
        parameters=[fleet_file, {'use_sim_time': True, 'map_yaml': map_yaml,
                                 'autostart': LaunchConfiguration('start_mission')
                                 .perform(context).lower() == 'true'}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # The Fast DDS shared-memory transport lost service responses and discovery under the
        # load of the start-up (lifecycle and spawner timeouts, BT errors, missions of 170-250 s
        # instead of 120 s). With UDP only, the same runs took 116-126 s.
        # dds_udp_only:=false keeps the default transport.
        DeclareLaunchArgument('dds_udp_only', default_value='true'),
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4',
                               condition=IfCondition(LaunchConfiguration('dds_udp_only'))),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('robot_types', default_value='fleet',
                              description='fleet = robot_type.<id> of fleet.yaml; or one of '
                                          'standard | high_lift | mecanum for all robots'),
        DeclareLaunchArgument('start_mission', default_value='false',
                              description='Start the fleet mission automatically'),
        DeclareLaunchArgument('mission', default_value='default',
                              description='default (3 boxes to the shelves) | racks (3 boxes to '
                                          'the two-level racks, docs/racks.md) | carry (two '
                                          'robots carry one long load, docs/two_robot_carry.md) '
                                          '| a path'),
        DeclareLaunchArgument('world', default_value='default',
                              description='default (the warehouse with two columns) | open (no '
                                          'columns, wide places for the big load) | columns '
                                          '(the same, the columns 5 m apart) | the name of '
                                          'worlds/warehouse_<name>.sdf'),
        OpaqueFunction(function=mission_file),
        OpaqueFunction(function=gazebo),
        OpaqueFunction(function=robots),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', share('forklift_bringup', 'rviz', 'multi.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
