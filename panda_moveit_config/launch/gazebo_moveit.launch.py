from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config = MoveItConfigsBuilder(
        "fer", package_name="panda_moveit_config"
    ).to_moveit_configs()

    package = Path(get_package_share_directory("panda_moveit_config"))
    rviz_config = package / "config/moveit.rviz"
    sim_time = {"use_sim_time": True}

    return LaunchDescription([
        # The MoveIt model uses "base"; the Gazebo model is anchored to "world".
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=[
                "--frame-id", "world",
                "--child-frame-id", "base",
            ],
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[config.to_dict(), sim_time],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(rviz_config)],
            parameters=[
                config.robot_description,
                config.robot_description_semantic,
                config.robot_description_kinematics,
                config.planning_pipelines,
                config.joint_limits,
                sim_time,
            ],
            output="screen",
        ),
    ])
