"""Launch Gazebo, SLAM, the Nav2 controller, and the Dijkstra navigator."""

import os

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
    """Create the simulation and Dijkstra-controlled navigation nodes."""
    package_share = get_package_share_directory('robot_livreur')
    use_sim_time = LaunchConfiguration('use_sim_time')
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

    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', '/cmd_vel')],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_dijkstra',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['controller_server'],
            }
        ],
    )

    dijkstra_navigator = Node(
        package='robot_livreur',
        executable='dijkstra_navigator',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'map_topic': '/map',
                'goal_topic': '/goal_pose',
                'path_topic': '/dijkstra_path',
                'map_frame': 'map',
                'base_frame': 'base_footprint',
                'controller_id': 'FollowPath',
                'goal_checker_id': 'goal_checker',
                'progress_checker_id': 'progress_checker',
            }
        ],
    )

    logger = get_logger(__name__)

    def on_bootstrap_exit(event, _context):
        if event.returncode != 0:
            logger.error(
                'Mapping bootstrap failed; Dijkstra navigation stopped.'
            )
            return [
                Shutdown(
                    reason='No initial Cartographer map is available.'
                )
            ]
        return [
            LogInfo(msg='Initial map ready; starting Dijkstra navigation.'),
            controller,
            lifecycle_manager,
            dijkstra_navigator,
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use the Gazebo simulation clock.',
            ),
            simulation,
            bootstrap,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=bootstrap,
                    on_exit=on_bootstrap_exit,
                )
            ),
        ]
    )
