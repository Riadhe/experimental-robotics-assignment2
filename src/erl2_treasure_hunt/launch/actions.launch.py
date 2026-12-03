"""PlanSys2 + our 5 action performers + ArUco detector + oracle (step 4 test).

Start the simulation, the /scan bridge, AMCL and Nav2 first, then:
    ros2 launch erl2_treasure_hunt actions.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    domain = os.path.join(get_package_share_directory('treasure_hunt'),
                          'pddl', 'treasure_domain.pddl')

    # Domain Expert, Problem Expert, Planner, Executor, lifecycle manager
    plansys2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_bringup'),
            'launch', 'plansys2_bringup_launch_distributed.py')),
        launch_arguments={'model_file': domain}.items())

    oracle = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('treasure_hunt'), 'launch', 'oracle.launch.py')))

    sim = {'use_sim_time': True}

    def action(executable, name, extra=None):
        params = [sim, {'action_name': name}]
        if extra:
            params.append(extra)
        return Node(package='erl2_treasure_hunt', executable=executable,
                    name=name + '_action', parameters=params, output='screen')

    return LaunchDescription([
        plansys2,
        oracle,
        Node(package='erl1_perception', executable='aruco_detector',
             name='aruco_detector', parameters=[sim], output='screen'),
        action('move_to_action', 'move_to'),
        action('search_marker_action', 'search_marker', {'rate': 10.0}),
        action('read_clue_action', 'read_clue'),
        action('oracle_check_action', 'pick_key'),
        action('oracle_check_action', 'claim_treasure'),
    ])