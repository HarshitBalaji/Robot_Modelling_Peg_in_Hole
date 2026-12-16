"""Manual, opt-in execution. Restart the world for each trial."""
import argparse
import math
import sys
import rclpy
from rclpy.utilities import remove_ros_args
from .config import get_case
from .robot_client import RobotClient

def run(scenario, argv=None):
    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(description=f'Run {scenario}. Default: position at the hole, no insertion.')
    parser.add_argument('--case', default='t1')
    parser.add_argument('--insert', action='store_true', help='also command the contact-rich insertion')
    parser.add_argument('--grip-width', type=float, default=0.0095, help='S08 commanded finger separation, metres')
    args = parser.parse_args(remove_ros_args(args=argv)[1:])
    key, cfg = get_case(scenario,args.case)
    rclpy.init(args=argv)
    node = rclpy.create_node(f'benchmark_{key}')
    try:
        robot = RobotClient(node)
        node.get_logger().info(f'{cfg["title"]}: {key}. Confirm matching world is loaded and peg is correctly held.')
        # Launch starts at the original ros_home. Peg initially rests on its own pedestal.
        # Prevent accidentally running the pickup sequence a second time from another pose.
        current = robot.pose().pose.position
        center = cfg['peg_center_xyz']
        pickup_tcp = [center[0], center[1], center[2]+0.0066]
        error = math.sqrt(sum((a-b)**2 for a,b in zip([current.x,current.y,current.z],pickup_tcp)))
        if error > 0.008:
            raise RuntimeError(f'Robot is not at original pickup pose ({error:.3f} m error). Restart the setup.')
        if cfg['attachment'] == 'grasped':
            node.get_logger().info('Closing the fingers around the separate peg. Verify no slip.')
            robot.gripper(args.grip_width)
        # Lift the peg straight up off the pedestal first, away from its supporting surface.
        robot.cartesian([0,0,0.05], speed=0.025, step=0.002)
        robot.move_pose(cfg['preapproach_xyz'], cfg['approach_quat_xyzw'])
        # Correct the residual translation from the actual pose, rather than adding
        # 60 mm to a possibly imperfectly tracked pre-approach pose.
        start = robot.pose().pose.position
        delta = [a-b for a,b in zip(cfg['approach_xyz'], [start.x,start.y,start.z])]
        if math.sqrt(sum(x*x for x in delta)) > 0.075:
            raise RuntimeError('Pre-approach pose error too large; stop and inspect.')
        robot.cartesian(delta, speed=0.015, step=0.001)
        reached = robot.pose()
        node.get_logger().info(f'At approach pose: {reached.pose.position}. Inspect the 10 mm approach gap.')
        goal_error = math.sqrt(sum((a-b)**2 for a,b in zip(cfg['approach_xyz'],
            [reached.pose.position.x,reached.pose.position.y,reached.pose.position.z])))
        node.get_logger().info(f'Commanded TCP position residual: {goal_error*1000:.3f} mm (not peg metrology).')
        if not args.insert:
            node.get_logger().info('Setup demonstration complete. No insertion commanded.')
            return 0
        if goal_error > 0.002:
            raise RuntimeError('Approach error exceeds 2 mm demonstration limit. No insertion commanded.')
        node.get_logger().warn('Starting insertion in simulation; position control, no force abort or metrology.')
        distance = cfg['approach_distance'] + cfg['insertion_depth']
        robot.cartesian([distance*x for x in cfg['axis']], speed=cfg['speed'])
        node.get_logger().info('Command completed. This is NOT a geometric success verdict.')
        return 0
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
