# panda_arm_control

Reusable ROS 2 Jazzy C++ node for the existing Panda/FER model. It uses the original MoveIt groups `fer_arm`, `fer_hand`, end-effector `fer_hand_tcp`, and planning frame `base`. It does not depend on the benchmark package.

## Launch on top of the original simulator

Terminal 1: launch either original simulator (Gazebo or MuJoCo, not both). Terminal 2:

```bash
ros2 launch panda_arm_control moveit_control.launch.py rviz:=true
```

This launches MoveIt and the control node. Do not start a second move_group or robot_state_publisher. If move_group is already running, use `arm_control.launch.py` instead.

Services (all distances in metres):

```bash
ros2 service call /panda/get_current_pose panda_arm_control/srv/GetCurrentPose '{}'
ros2 service call /panda/move_to_joints panda_arm_control/srv/MoveToJoints '{positions: [0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854], velocity_scale: 0.1}'
ros2 service call /panda/set_gripper panda_arm_control/srv/SetGripper '{width: 0.04}'
ros2 service call /panda/move_cartesian panda_arm_control/srv/MoveCartesian '{displacement: {x: 0.0, y: 0.0, z: 0.02}, speed: 0.01, step: 0.001}'
```

`MoveToPose` takes a `geometry_msgs/PoseStamped` target and a velocity scale. Use `base` for the target frame. The gripper command is total opening, mapped to half width for the controlled finger joint. This is position control, not force control. Cartesian speed is implemented by slowing down MoveIt's time-parameterized path to a minimum duration, not a closed-loop constant-speed servo. Self-collision checking stays enabled; unregistered simulator objects are not checked by MoveIt.

The packaged `config/fer.urdf` is an unchanged copy of the workspace-root planning URDF. It avoids the original MoveIt xacro's absolute `/workspace/fer.urdf` dependency. The existing robot description and MoveIt configuration package are not edited. The new launch raises only the IK timeout to 0.1 s. The service node serializes requests and does not execute incomplete Cartesian paths.

**Validation:** source inspection and Python launch syntax only in the authoring environment; ROS/MoveIt compilation and runtime validation remain necessary.
