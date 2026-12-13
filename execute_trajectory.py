import json
import rclpy

from pathlib import Path
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration


class TrajectoryExecutor(Node):

    def __init__(self):
        super().__init__('trajectory_executor')

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        self.current_positions = {}

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

    def joint_state_callback(self, msg):
        self.current_positions = dict(zip(msg.name, msg.position))

    def execute(self):

        path = Path('/workspace/planned_trajectory.json')

        if not path.exists():
            self.get_logger().error('Trajectory JSON not found.')
            return

        with path.open() as file:
            data = json.load(file)

        joint_names = data['joint_names']
        points_data = data['points']

        if not points_data:
            self.get_logger().error('Trajectory contains no points.')
            return

        self.get_logger().info('Waiting for current joint states...')

        for _ in range(50):
            if all(j in self.current_positions for j in joint_names):
                break
            rclpy.spin_once(self, timeout_sec=0.1)

        if not all(j in self.current_positions for j in joint_names):
            self.get_logger().error('Could not receive all joint states.')
            return

        first_positions = points_data[0]['positions']

        for joint, expected in zip(joint_names, first_positions):
            actual = self.current_positions[joint]

            if abs(actual - expected) > 0.02:
                self.get_logger().error(
                    f'Start position mismatch: {joint}: '
                    f'current={actual:.4f}, expected={expected:.4f}'
                )
                return

        self.get_logger().info('Starting positions verified.')

        trajectory = JointTrajectory()
        trajectory.joint_names = joint_names

        for item in points_data:
            point = JointTrajectoryPoint()
            point.positions = item['positions']
            point.velocities = item['velocities']
            point.accelerations = item['accelerations']
            point.effort = item['effort']

            point.time_from_start = Duration(
                sec=item['time_from_start']['sec'],
                nanosec=item['time_from_start']['nanosec']
            )

            trajectory.points.append(point)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        goal.goal_time_tolerance = Duration(sec=2, nanosec=0)

        self.get_logger().info('Waiting for trajectory controller...')

        if not self.action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Trajectory action server unavailable.')
            return

        self.get_logger().info('Sending trajectory to Gazebo...')

        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if not future.done() or future.result() is None:
            self.get_logger().error('Goal submission timed out.')
            return

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Controller rejected the trajectory.')
            return

        self.get_logger().info('Trajectory accepted. Executing...')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=10.0
        )

        if not result_future.done():
            self.get_logger().error(
                'Execution timed out. Check Gazebo and controller status.'
            )
            return

        result = result_future.result().result

        self.get_logger().info(
            f'Controller error code: {result.error_code}'
        )
        self.get_logger().info(
            f'Controller message: {result.error_string}'
        )

        if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info('SUCCESS: Trajectory executed.')
        else:
            self.get_logger().error('Trajectory execution failed.')


def main():
    rclpy.init()
    node = TrajectoryExecutor()

    try:
        node.execute()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
