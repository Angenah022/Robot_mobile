import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition

from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # ------------------------------------------------------------
    # 1. Localisation des packages
    # ------------------------------------------------------------

    robot_livreur_dir = get_package_share_directory("robot_livreur")
    ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")
    turtlebot3_gazebo_dir = get_package_share_directory("turtlebot3_gazebo")
    cartographer_dir = get_package_share_directory("turtlebot3_cartographer")
    rviz_config_file = os.path.join(
        robot_livreur_dir,
        "config",
        "robot_livreur.rviz"
    )

    # ------------------------------------------------------------
    # 2. Fichiers de configuration
    # ------------------------------------------------------------

    world_file = os.path.join(
        robot_livreur_dir,
        "worlds",
        "delivery_world.sdf"
    )

    robot_model_file = os.path.join(
        turtlebot3_gazebo_dir,
        "models",
        "turtlebot3_burger",
        "model.sdf"
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_cartographer = LaunchConfiguration("enable_cartographer")
    obstacle_stop_distance = LaunchConfiguration(
        "obstacle_stop_distance"
    )
    sensor_timeout = LaunchConfiguration("sensor_timeout")
    recovery_delay = LaunchConfiguration("recovery_delay")
    lidar_fault = LaunchConfiguration("lidar_fault")
    odometry_fault = LaunchConfiguration("odometry_fault")
    localization_fault = LaunchConfiguration(
        "localization_fault"
    )

    # ------------------------------------------------------------
    # 3. Variables d'environnement
    # ------------------------------------------------------------

    set_tb3_model = SetEnvironmentVariable(
        name="TURTLEBOT3_MODEL",
        value="burger"
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.path.join(turtlebot3_gazebo_dir, "models")
    )

    # ------------------------------------------------------------
    # 4. Gazebo Harmonic
    # ------------------------------------------------------------

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_dir,
                "launch",
                "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": f"-r -v 1 {world_file}",
            "on_exit_shutdown": "true"
        }.items()
    )

    # ------------------------------------------------------------
    # 5. Spawn du TurtleBot3 Burger
    # ------------------------------------------------------------

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "burger",
            "-file", robot_model_file,
            "-x", "-4.0",
            "-y", "3.0",
            "-z", "0.1"
        ],
        output="log"
    )
    delayed_spawn = TimerAction(
        period=3.0,
        actions=[spawn_robot],
    )

    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom",
        arguments=[
            "--x", "-4.0",
            "--y", "3.0",
            "--z", "0.0",
            "--yaw", "0.0",
            "--frame-id", "map",
            "--child-frame-id", "odom",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="log",
    )

    # ------------------------------------------------------------
    # 6. Robot State Publisher
    # ------------------------------------------------------------

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                turtlebot3_gazebo_dir,
                "launch",
                "robot_state_publisher.launch.py"
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_rviz": "false"
        }.items()
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_file],
        parameters=[
            {"use_sim_time": use_sim_time}
        ],
        output="log"
    )

    safety_monitor = Node(
        package="robot_livreur",
        executable="safety_monitor",
        parameters=[
            {
                "obstacle_stop_distance": obstacle_stop_distance,
                "sensor_timeout": sensor_timeout,
                "recovery_delay": recovery_delay,
                "command_timeout": 0.5,
                "lidar_fault": lidar_fault,
                "odometry_fault": odometry_fault,
                "localization_fault": localization_fault,
            }
        ],
        output="screen"
    )

    # ------------------------------------------------------------
    # 7. Pont de communication Gazebo <-> ROS 2
    # ------------------------------------------------------------

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
        ],
        parameters=[
            {"use_sim_time": use_sim_time}
        ],
        remappings=[
            ("/cmd_vel", "/cmd_vel_safe")
        ],
        output="log"
    )

    # ------------------------------------------------------------
    # 8. Cartographer + RViz2
    # ------------------------------------------------------------

    cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                cartographer_dir,
                "launch",
                "cartographer.launch.py"
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time
        }.items(),
        condition=IfCondition(enable_cartographer)
    )

    # ------------------------------------------------------------
    # 9. Lancement général
    # ------------------------------------------------------------

    return LaunchDescription([

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true"
        ),
        DeclareLaunchArgument(
            "enable_cartographer",
            default_value="true",
            description="Start Cartographer to build a live map."
        ),
        DeclareLaunchArgument(
            "obstacle_stop_distance",
            default_value="0.5",
            description="Stop distance from a LiDAR return, in metres.",
        ),
        DeclareLaunchArgument(
            "sensor_timeout",
            default_value="1.0",
            description="Maximum age of LiDAR, odometry and TF data.",
        ),
        DeclareLaunchArgument(
            "recovery_delay",
            default_value="1.0",
            description="Healthy-data delay before allowing motion.",
        ),
        DeclareLaunchArgument(
            "lidar_fault",
            default_value="false",
            description="Force a simulated LiDAR loss.",
        ),
        DeclareLaunchArgument(
            "odometry_fault",
            default_value="false",
            description="Force a simulated odometry loss.",
        ),
        DeclareLaunchArgument(
            "localization_fault",
            default_value="false",
            description="Force a simulated localization/TF loss.",
        ),

        set_tb3_model,
        set_gz_resource_path,

        gazebo,
        delayed_spawn,
        robot_state_publisher,
        map_to_odom,
        safety_monitor,
        ros_gz_bridge,

        cartographer,
        rviz

    ])