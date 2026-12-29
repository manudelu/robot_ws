import os
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import (
    Command, EqualsSubstitution, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    robot_description_dir = get_package_share_directory("robot_description")

    world = LaunchConfiguration("world")
    world_arg = DeclareLaunchArgument(
        "world", default_value="empty", choices=["empty", "house", "obstacles"],
        description="Gazebo environment to load."
    )
    world_file = IfElseSubstitution(
        EqualsSubstitution(world, "empty"),
        "empty.sdf",
        PathJoinSubstitution([robot_description_dir, "worlds", [world, ".sdf"]]),
    )

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(robot_description_dir, "urdf", "robot.urdf.xacro"),
        description="Absolute path to robot URDF file."
    )

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model")]),
        value_type=str
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True
        }]
    )

    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[str(Path(robot_description_dir).parent.resolve())]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch"),
            "/gz_sim.launch.py"
        ]),
        launch_arguments=[("gz_args", [" -v 4", " -r ", world_file])]
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "/robot_description",
            "-name", "robot",
        ]
    )

    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        ],
        remappings=[
            ('/imu', '/imu/out'),
        ]
    )

    return LaunchDescription([
        world_arg,
        model_arg,
        robot_state_publisher,
        gazebo_resource_path,
        gazebo,
        gz_spawn_entity,
        gz_ros2_bridge,
    ])