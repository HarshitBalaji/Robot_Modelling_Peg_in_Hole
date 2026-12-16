from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def make_actions(case, world_file, temporary):
    package = Path(get_package_share_directory("panda_gazebo_bringup"))
    controllers = package / "config/controllers.yaml"
    initial = yaml.safe_load(
        (package / "config/initial_positions.yaml").read_text()
    )["initial_positions"]

    robot = ET.parse(package / "urdf/fer.urdf").getroot()
    # Same robot design; only configure the existing controller's initial finger opening.
    finger = 0.02 if case['attachment'] == 'grasped' else 0.0065
    initial.update(fer_finger_joint1=finger, fer_finger_joint2=finger)

    # Resolve mesh paths before Gazebo loads the model.
    for mesh in robot.findall(".//mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith("package://"):
            name, relative = filename[len("package://"):].split("/", 1)
            mesh.set(
                "filename",
                "file://" + str(Path(get_package_share_directory(name)) / relative),
            )

    control = ET.SubElement(
        robot, "ros2_control", name="FerGazebo", type="system"
    )
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = (
        "gz_ros2_control/GazeboSimSystem"
    )

    joints = [f"fer_joint{i}" for i in range(1, 8)]
    joints += ["fer_finger_joint1", "fer_finger_joint2"]

    for name in joints:
        joint = ET.SubElement(control, "joint", name=name)
        if name != "fer_finger_joint2":
            ET.SubElement(joint, "command_interface", name="position")
        position = ET.SubElement(joint, "state_interface", name="position")
        value = initial.get(name, initial.get("fer_finger_joint1", 0.02))
        ET.SubElement(position, "param", name="initial_value").text = str(value)
        ET.SubElement(joint, "state_interface", name="velocity")

    gazebo = ET.SubElement(robot, "gazebo")
    plugin = ET.SubElement(
        gazebo, "plugin",
        filename="libgz_ros2_control-system.so",
        name="gz_ros2_control::GazeboSimROS2ControlPlugin",
    )
    ET.SubElement(plugin, "parameters").text = str(controllers)

    # Gazebo's built-in detachable joint links the separate peg MODEL to the arm.
    # fer_link7 survives URDF fixed-joint lumping; the hand itself can be lumped.
    if case['attachment'] == 'fixed':
        attach = ET.SubElement(gazebo, 'plugin', filename='gz-sim-detachable-joint-system',
                              name='gz::sim::systems::DetachableJoint')
        for name, value in {'parent_link':'fer_link7', 'child_model':'benchmark_peg',
                            'child_link':'peg', 'attach_topic':'/benchmark/peg/attach',
                            'detach_topic':'/benchmark/peg/detach', 'output_topic':'/benchmark/peg/attached',
                            'suppress_child_warning':'true'}.items():
            ET.SubElement(attach,name).text=value
    description = ET.tostring(robot, encoding="unicode")
    model_file = Path(temporary.name) / "fer.urdf"
    model_file.write_text(description)

    gz_launch = (
        Path(get_package_share_directory("ros_gz_sim"))
        / "launch/gz_sim.launch.py"
    )

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={"gz_args": "-r " + str(world_file)}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {"robot_description": description, "use_sim_time": True}
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/world/benchmark/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
            ],
            remappings=[("/world/benchmark/clock", "/clock")],
            output="screen",
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-world", "benchmark", "-name", "panda",
                "-file", str(model_file),
            ],
            output="screen",
        ),
    ]

    for controller in (
        "joint_state_broadcaster",
        "fer_arm_controller",
        "fer_hand_controller",
    ):
        actions.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                controller,
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "90",
                "--param-file", str(controllers),
            ],
            output="screen",
        ))

    return actions
