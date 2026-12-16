from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    model = Path(get_package_share_directory('panda_arm_control')) / 'config/fer.urdf'
    cfg = (MoveItConfigsBuilder('fer', package_name='panda_moveit_config')
           .robot_description(file_path=str(model)).to_moveit_configs())
    return LaunchDescription([Node(package='panda_arm_control', executable='arm_control_node',
        parameters=[cfg.to_dict(), {'use_sim_time': True, 'robot_description_kinematics.fer_arm.kinematics_solver_timeout': 0.1}], output='screen')])
