from pathlib import Path
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, LogInfo
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from panda_peg_benchmark.config import get_case
from panda_peg_benchmark.worlds import stage_world

def setup(context):
    sim = LaunchConfiguration('simulator').perform(context)
    scenario = LaunchConfiguration('scenario').perform(context)
    test_case = LaunchConfiguration('case').perform(context)
    key, case = get_case(scenario, test_case)
    temporary = tempfile.TemporaryDirectory(prefix='peg_world_')
    world = stage_world(sim, key, case, temporary.name)
    if sim == 'gazebo':
        from panda_peg_benchmark.gazebo_bringup import make_actions
    else:
        from panda_peg_benchmark.mujoco_bringup import make_actions
    actions = make_actions(case, world, temporary)
    control_launch = Path(get_package_share_directory('panda_arm_control')) / 'launch/moveit_control.launch.py'
    actions += [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(control_launch)),
                 launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
                 condition=IfCondition(LaunchConfiguration('control'))),
                LogInfo(msg=f'Setup {key}: {case["title"]}. Robot will not run a scenario automatically.'),
                RegisterEventHandler(OnShutdown(on_shutdown=lambda event, context: temporary.cleanup()))]
    return actions

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulator', default_value='gazebo', choices=['gazebo','mujoco']),
        DeclareLaunchArgument('scenario', default_value='s01'),
        DeclareLaunchArgument('case', default_value='t1'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('control', default_value='true'),
        OpaqueFunction(function=setup),
    ])
