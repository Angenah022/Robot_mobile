"""Run an automatic Dijkstra delivery using the known Gazebo world map."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Start the robot at the SDF start marker and send it to the goal."""
    package_share = get_package_share_directory('robot_livreur')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = os.path.join(package_share, 'config', 'nav2_autonomy.yaml')
    map_file = os.path.join(package_share, 'maps', 'delivery_world.yaml')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'enable_cartographer': 'false',
        }.items(),
    )
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'yaml_filename': map_file,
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
        name='lifecycle_manager_dijkstra_delivery',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['map_server', 'controller_server'],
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
                'auto_goal': True,
                'auto_goal_x': 4.0,
                'auto_goal_y': -3.0,
            }
        ],
    )
    mission_journal = Node(
        package='robot_livreur',
        executable='mission_journal',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'algorithm': 'Dijkstra',
                'sample_period': 1.0,
                'sensor_timeout': 1.0,
            }
        ],
    )
    mission_dashboard = Node(
        package='robot_livreur',
        executable='mission_dashboard',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use the Gazebo simulation clock.',
            ),
            simulation,
            map_server,
            controller,
            lifecycle_manager,
            dijkstra_navigator,
            mission_dashboard,
            mission_journal,
        ]
    )
