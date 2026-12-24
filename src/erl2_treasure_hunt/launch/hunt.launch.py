"""Planned treasure hunt: everything in one launch.

  1. Simulation (erl1, treasure_world) + /scan bridge
  2. Nav2: map server + AMCL on our map, planner and controller servers
  3. PlanSys2 (domain of the treasure_hunt package, POPF) + oracle + ArUco detector
  4. The 5 action performers
  5. The mission controller (after a delay, when everything is up)

Usage:
    ros2 launch erl2_treasure_hunt hunt.launch.py
    ros2 launch erl2_treasure_hunt hunt.launch.py clues:=/path/to/other_clues.yaml
    ros2 launch erl2_treasure_hunt hunt.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('erl2_treasure_hunt')
    pkg_erl1 = get_package_share_directory('erl1')
    pkg_hunt = get_package_share_directory('treasure_hunt')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_plansys2 = get_package_share_directory('plansys2_bringup')

    def include(path, args=None):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                        launch_arguments=(args or {}).items())

    sim = {'use_sim_time': True}

    clues_arg = DeclareLaunchArgument(
        'clues', default_value=os.path.join(pkg_hunt, 'config', 'clues.yaml'),
        description='Definition of the hunt read by the oracle')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Open RViz')
    delay_arg = DeclareLaunchArgument(
        'start_delay', default_value='20.0',
        description='Seconds before the mission starts (Nav2 and PlanSys2 must be up)')

    # 1. Simulation. The ArUco box models must be in the Gazebo resource path
    models = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_erl1, 'models'))
    simulation = include(os.path.join(pkg_erl1, 'launch', 'spawn_assignment2.launch.py'),
                         {'rviz': LaunchConfiguration('rviz')})
    # The lidar bridge is commented out in spawn_assignment2.launch.py
    scan_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                       name='scan_bridge',
                       arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
                       parameters=[sim], output='screen')

    # 2. Nav2 on our map (map frame = Gazebo world frame, AMCL starts at (0, -2))
    localization = include(os.path.join(pkg_nav2, 'launch', 'localization_launch.py'), {
        'use_sim_time': 'true',
        'map': os.path.join(pkg, 'maps', 'treasure_map.yaml'),
        'params_file': os.path.join(pkg, 'config', 'amcl_localization.yaml')})
    navigation = include(os.path.join(pkg_nav2, 'launch', 'navigation_launch.py'), {
        'use_sim_time': 'true',
        'params_file': os.path.join(pkg, 'config', 'navigation.yaml')})

    # 3. PlanSys2 with the reference domain, oracle, ArUco detector
    plansys2 = include(os.path.join(pkg_plansys2, 'launch',
                                    'plansys2_bringup_launch_distributed.py'), {
        'model_file': os.path.join(pkg_hunt, 'pddl', 'treasure_domain.pddl'),
        'params_file': os.path.join(pkg, 'config', 'plansys2_params.yaml')})
    oracle = Node(package='treasure_hunt', executable='oracle', name='oracle',
                  parameters=[LaunchConfiguration('clues')], output='screen')
    detector = Node(package='erl1_perception', executable='aruco_detector',
                    name='aruco_detector', parameters=[sim], output='screen')

    # 4. Action performers (one node per PDDL action)
    def action(executable, name, extra=None):
        params = [sim, {'action_name': name}] + ([extra] if extra else [])
        return Node(package='erl2_treasure_hunt', executable=executable,
                    name=name + '_action', parameters=params, output='screen')

    actions = [
        action('move_to_action', 'move_to'),
        action('search_marker_action', 'search_marker',
               {'rate': 10.0, 'search_speed': 0.7, 'max_omega': 0.7}),
        action('read_clue_action', 'read_clue'),
        action('oracle_check_action', 'pick_key'),
        action('oracle_check_action', 'claim_treasure'),
    ]

    # 5. Mission controller, once everything is running
    controller = TimerAction(
        period=LaunchConfiguration('start_delay'),
        actions=[Node(package='erl2_treasure_hunt', executable='mission_controller',
                      name='mission_controller', output='screen')])

    return LaunchDescription([
        clues_arg, rviz_arg, delay_arg, models,
        simulation, scan_bridge,
        localization, navigation,
        plansys2, oracle, detector,
        *actions,
        controller,
    ])