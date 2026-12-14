"""Reusable launch actions for recorded delivery missions."""

from datetime import datetime
from pathlib import Path

from launch.actions import ExecuteProcess


def create_mission_recorder(algorithm: str) -> tuple[str, ExecuteProcess]:
    """Create a unique mission directory and its rosbag2 recorder action."""
    stamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
    algorithm_slug = algorithm.lower().replace('*', 'star')
    recording_directory = (
        Path.home()
        / 'robot_livreur_ws'
        / 'recordings'
        / f'{algorithm_slug}_{stamp}'
    )
    bag_directory = recording_directory / 'bag'
    topics = [
        '/clock',
        '/scan',
        '/odom',
        '/tf',
        '/tf_static',
        '/joint_states',
        '/robot_description',
        '/map',
        '/cmd_vel',
        '/cmd_vel_safe',
        '/dijkstra_path',
        '/astar_path',
        '/mission_dashboard',
        '/mission_events',
    ]
    recorder = ExecuteProcess(
        cmd=[
            'ros2',
            'bag',
            'record',
            '--use-sim-time',
            '--storage',
            'mcap',
            '--output',
            str(bag_directory),
            '--custom-data',
            f'algorithm={algorithm}',
            'obstacle_stop_distance_m=0.5',
            '--topics',
            *topics,
        ],
        output='screen',
        name='mission_recorder',
    )
    return str(recording_directory), recorder
