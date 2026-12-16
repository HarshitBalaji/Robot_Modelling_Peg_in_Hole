from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def make_actions(case, world_file, temporary):
    package = Path(get_package_share_directory("panda_mujoco_bringup"))
    controllers = package / "config/controllers.yaml"
    initial = yaml.safe_load(
        (package / "config/initial_positions.yaml").read_text()
    )["initial_positions"]

    robot = ET.parse(package / "urdf/fer.urdf").getroot()
    # Same robot design; only configure the existing controller's initial finger opening.
    finger = 0.02 if case['attachment'] == 'grasped' else 0.0065
    initial.update(fer_finger_joint1=finger, fer_finger_joint2=finger)
    control = ET.SubElement(
        robot, "ros2_control", name="FerMuJoCo", type="system"
    )
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = (
        "mujoco_ros2_control/MujocoSystemInterface"
    )
    ET.SubElement(hardware, "param", name="mujoco_model").text = str(
        world_file
    )
    ET.SubElement(hardware, "param", name="initial_keyframe").text = "ros_home"

    joints = [f"fer_joint{i}" for i in range(1, 8)]
    joints.append("fer_finger_joint1")
    for name in joints:
        joint = ET.SubElement(control, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="position")
        position = ET.SubElement(joint, "state_interface", name="position")
        ET.SubElement(position, "param", name="initial_value").text = str(
            initial[name]
        )
        ET.SubElement(joint, "state_interface", name="velocity")

    description = ET.tostring(robot, encoding="unicode")
    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {"robot_description": description, "use_sim_time": True}
            ],
            output="screen",
        ),
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            parameters=[str(controllers), {"use_sim_time": True}],
            remappings=[
                ("/controller_manager/robot_description", "/robot_description")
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
