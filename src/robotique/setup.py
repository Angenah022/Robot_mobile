from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'robot_livreur'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')
        ),
        (
            os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*')
        ),
        (
            os.path.join('share', package_name, 'maps'),
            glob('maps/*')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ranto',
    maintainer_email='ranto@example.com',
    description='Robot livreur autonome avec recherche de chemin et evitement des obstacles',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bootstrap_mapping = robot_livreur.autonomy.bootstrap_mapping:main',
            'frontier_explorer = robot_livreur.autonomy.frontier_explorer:main',
            'dijkstra_navigator = robot_livreur.autonomy.dijkstra_navigator:main',
            'astar_navigator = robot_livreur.autonomy.astar_navigator:main',
            'mission_dashboard = robot_livreur.autonomy.mission_dashboard:main',
            'safety_monitor = robot_livreur.autonomy.safety_monitor:main',
            'mission_journal = robot_livreur.autonomy.mission_journal:main',
            'analyze_mission = robot_livreur.mission_replay:main',
        ],
    },
)
