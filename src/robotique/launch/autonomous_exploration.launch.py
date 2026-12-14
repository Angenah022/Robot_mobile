"""Launch the simulator, autonomous mapping, Nav2, and frontier exploration."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create the staged autonomous exploration launch description."""
    package_share = get_package_share_directory('robot_livreur')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_output = LaunchConfiguration('map_output')
    params_file = os.path.join(package_share, 'config', 'nav2_autonomy.yaml')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    bootstrap = Node(
        package='robot_livreur',
        executable='bootstrap_mapping',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'bootstrap_speed': 0.05,
                'max_forward_distance': 2.8,
                'safe_stop_distance': 0.6,
            }
        ],
    )

    navigation_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', '/cmd_vel')],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', '/cmd_vel')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'node_names': [
                        'controller_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                    ],
                }
            ],
        ),
    ]

    explorer = Node(
        package='robot_livreur',
        executable='frontier_explorer',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'min_x': -9.0,
                'max_x': 9.0,
                'min_y': -9.0,
                'max_y': 9.0,
                'minimum_frontier_cells': 3,
                'no_frontier_cycles': 60,
            }
        ],
    )

    map_saver = Node(
        package='nav2_map_server',
        executable='map_saver_cli',
        arguments=['-f', map_output],
        output='screen',
        parameters=[{'map_subscribe_transient_local': False}],
    )

    logger = get_logger(__name__)

    def on_bootstrap_exit(event, _context):
        if event.returncode != 0:
            logger.error(
                'Map bootstrap failed; autonomous navigation aborted.'
            )
            return [
                Shutdown(
                    reason='No usable initial Cartographer map.'
                ),
            ]
        return [
            LogInfo(msg='Initial map is ready; starting Nav2 exploration.'),
            *navigation_nodes,
            explorer,
        ]

    def on_explorer_exit(event, _context):
        if event.returncode != 0:
            logger.error(
                'Frontier exploration failed; map was not saved.'
            )
            return [
                Shutdown(reason='Autonomous exploration failed.'),
            ]
        return [
            LogInfo(msg='Exploration complete; saving a separate map.'),
            map_saver,
        ]

    def on_map_saved(_event, _context):
        return [Shutdown(reason='Autonomous mapping result saved.')]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use the Gazebo simulation clock.',
            ),
            DeclareLaunchArgument(
                'map_output',
                default_value=str(
                    Path.home()
                    / 'robot_livreur_ws'
                    / 'src'
                    / 'robotique'
                    / 'maps'
                    / 'delivery_map_autonomous'
                ),
                description='Output basename for the newly explored map.',
            ),
            simulation,
            bootstrap,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=bootstrap,
                    on_exit=on_bootstrap_exit,
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=explorer,
                    on_exit=on_explorer_exit,
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=map_saver,
                    on_exit=on_map_saved,
                )
            ),
        ]
    )
