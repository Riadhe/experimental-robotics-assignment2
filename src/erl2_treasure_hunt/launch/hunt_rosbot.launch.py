"""Planned treasure hunt on the real ROSbot (rosbot_3).

The robot runs its own driver (camera, lidar, odometry, TF on /tf). On the laptop:
  - Nav2 + AMCL on the lab map (config/rosbot, maps/lab_map)       [nav2:=true]
  - PlanSys2, oracle, ArUco detector, the 5 action performers, the mission controller

Over WiFi, starting ~30 nodes at once delays the robot's TF: start Nav2 first, then the rest:
    T1: ros2 launch nav2_bringup localization_launch.py ...   (see README)
    T2: ros2 launch nav2_bringup navigation_launch.py ...
    T3: ros2 launch erl2_treasure_hunt hunt_rosbot.launch.py nav2:=false start_delay:=15.0

Options: clues:=/path/to/clues.yaml   start_delay:=<s>   nav2:=true|false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('erl2_treasure_hunt')
    pkg_hunt = get_package_share_directory('treasure_hunt')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_plansys2 = get_package_share_directory('plansys2_bringup')
    cfg = os.path.join(pkg, 'config', 'rosbot')
    locations = os.path.join(cfg, 'locations_lab.yaml')
    ns = '/rosbot_3'

    real = {'use_sim_time': False}

    clues_arg = DeclareLaunchArgument(
        'clues', default_value=os.path.join(pkg_hunt, 'config', 'clues.yaml'),
        description='Definition of the hunt read by the oracle')
    delay_arg = DeclareLaunchArgument(
        'start_delay', default_value='20.0',
        description='Seconds before the mission starts (Nav2 and PlanSys2 must be up)')
    nav2_arg = DeclareLaunchArgument(
        'nav2', default_value='true',
        description='Also start Nav2 + AMCL (false if they run in other terminals)')

    # Nav2 on the lab map. Frames rosbot_3/..., topics /rosbot_3/..., slow speeds
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'localization_launch.py')),
        launch_arguments={'use_sim_time': 'false',
                          'map': os.path.join(pkg, 'maps', 'lab_map.yaml'),
                          'params_file': os.path.join(cfg, 'amcl_rosbot.yaml')}.items(),
        condition=IfCondition(LaunchConfiguration('nav2')))
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'false',
                          'params_file': os.path.join(cfg, 'nav2_rosbot.yaml')}.items(),
        condition=IfCondition(LaunchConfiguration('nav2')))

    # PlanSys2 (same domain and solver as in simulation), oracle, detector
    plansys2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_plansys2, 'launch', 'plansys2_bringup_launch_distributed.py')),
        launch_arguments={
            'model_file': os.path.join(pkg_hunt, 'pddl', 'treasure_domain.pddl'),
            'params_file': os.path.join(pkg, 'config', 'plansys2_params.yaml')}.items())
    oracle = Node(package='treasure_hunt', executable='oracle', name='oracle',
                  parameters=[LaunchConfiguration('clues')], output='screen')
    # Compressed images: raw images over WiFi block the lidar and TF messages
    detector = Node(package='erl1_perception', executable='aruco_detector',
                    name='aruco_detector', output='screen',
                    parameters=[real, {'image_topic': ns + '/camera/rgb/image_raw',
                                       'image_transport': 'compressed'}])

    def action(executable, name, extra=None):
        params = [real, {'action_name': name}] + ([extra] if extra else [])
        return Node(package='erl2_treasure_hunt', executable=executable,
                    name=name + '_action', parameters=params, output='screen')

    actions = [
        action('move_to_action', 'move_to', {'locations_file': locations}),
        action('search_marker_action', 'search_marker', {
            'rate': 10.0, 'cmd_vel_topic': ns + '/cmd_vel',
            'search_speed': 0.25, 'max_omega': 0.25, 'k_align': 0.8,
            'center_tolerance': 0.1, 'timeout': 90.0}),
        action('read_clue_action', 'read_clue'),
        action('oracle_check_action', 'pick_key'),
        action('oracle_check_action', 'claim_treasure'),
    ]

    controller = TimerAction(
        period=LaunchConfiguration('start_delay'),
        actions=[Node(package='erl2_treasure_hunt', executable='mission_controller',
                      name='mission_controller', output='screen',
                      parameters=[{'locations_file': locations}])])

    return LaunchDescription([
        clues_arg, delay_arg, nav2_arg,
        localization, navigation,
        plansys2, oracle, detector,
        *actions,
        controller,
    ])