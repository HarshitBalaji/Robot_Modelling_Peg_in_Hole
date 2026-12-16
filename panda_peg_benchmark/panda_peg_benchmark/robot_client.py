"""Small simulator-independent ROS client. Every failed motion stops the script."""
import rclpy
from panda_arm_control.srv import MoveToPose, MoveToJoints, MoveCartesian, SetGripper, GetCurrentPose

class RobotClient:
    def __init__(self, node):
        self.node = node
        self.clients = {name: node.create_client(service, '/panda/' + name) for name, service in {
            'move_to_pose': MoveToPose, 'move_to_joints': MoveToJoints,
            'move_cartesian': MoveCartesian, 'set_gripper': SetGripper,
            'get_current_pose': GetCurrentPose}.items()}

    def call(self, name, request):
        client = self.clients[name]
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(f'Service {name} unavailable: start benchmark.launch.py first')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=120.0)
        if not future.done():
            raise RuntimeError(f'{name} timed out. Motion may still be active; inspect simulator.')
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f'{name}: {getattr(response, "message", "No response")}')
        return response

    def move_pose(self, xyz, quat, scale=0.1):
        req = MoveToPose.Request()
        req.target.header.frame_id = 'base'
        req.target.pose.position.x, req.target.pose.position.y, req.target.pose.position.z = map(float, xyz)
        (req.target.pose.orientation.x, req.target.pose.orientation.y,
         req.target.pose.orientation.z, req.target.pose.orientation.w) = map(float, quat)
        req.velocity_scale = float(scale)
        return self.call('move_to_pose', req)

    def move_joints(self, positions, scale=0.1):
        req = MoveToJoints.Request(positions=list(map(float, positions)), velocity_scale=float(scale))
        return self.call('move_to_joints', req)

    def cartesian(self, xyz, speed=0.005, step=0.0005):
        req = MoveCartesian.Request()
        req.displacement.x, req.displacement.y, req.displacement.z = map(float, xyz)
        req.speed = float(speed)
        req.step = float(step)
        return self.call('move_cartesian', req)

    def gripper(self, width):
        return self.call('set_gripper', SetGripper.Request(width=float(width)))

    def pose(self):
        return self.call('get_current_pose', GetCurrentPose.Request()).pose
