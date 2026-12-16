from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    model = Path(get_package_share_directory('panda_arm_control')) / 'config/fer.urdf'
    config = (MoveItConfigsBuilder('fer', package_name='panda_moveit_config')
              .robot_description(file_path=str(model)).to_moveit_configs())
    params = [config.to_dict(), {'use_sim_time': True, 'robot_description_kinematics.fer_arm.kinematics_solver_timeout': 0.1}]
    rviz = Path(get_package_share_directory('panda_moveit_config')) / 'config/moveit.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id','world','--child-frame-id','base']),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=params, output='screen'),
        Node(package='panda_arm_control', executable='arm_control_node',
             parameters=params, output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d',str(rviz)],
             parameters=params, condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
