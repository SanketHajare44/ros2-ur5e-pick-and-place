import json
import rclpy
from pathlib import Path
from rclpy.node import Node
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint


class MoveItPlanningTest(Node):

    def __init__(self):
        super().__init__('moveit_planning_test')

        self.client = self.create_client(
            GetMotionPlan,
            '/plan_kinematic_path'
        )

    def test_planning(self):
        self.get_logger().info('Waiting for MoveIt planning service...')

        if not self.client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Planning service unavailable')
            return

        request = GetMotionPlan.Request()
        plan = MotionPlanRequest()

        plan.group_name = 'ur_manipulator'
        plan.pipeline_id = 'ompl'
        plan.num_planning_attempts = 5
        plan.allowed_planning_time = 5.0
        plan.max_velocity_scaling_factor = 0.1
        plan.max_acceleration_scaling_factor = 0.1

        constraints = Constraints()

        targets = {
            'shoulder_pan_joint': 0.10,
            'shoulder_lift_joint': -1.57,
            'elbow_joint': 0.0,
            'wrist_1_joint': -1.57,
            'wrist_2_joint': 0.0,
            'wrist_3_joint': 0.0,
        }

        for name, position in targets.items():
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = position
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)

        plan.goal_constraints.append(constraints)
        request.motion_plan_request = plan

        self.get_logger().info('Sending planning request...')

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)

        if not future.done():
            self.get_logger().error('Planning request timed out')
            return

        if future.exception():
            self.get_logger().error(f'Planning failed: {future.exception()}')
            return

        response = future.result().motion_plan_response

        self.get_logger().info(
            f'Planning error code: {response.error_code.val}'
        )
        self.get_logger().info(
            f'Planning time: {response.planning_time:.3f} seconds'
        )

        if response.error_code.val != 1:
            self.get_logger().error('Planning did not succeed.')
            return

        trajectory = response.trajectory.joint_trajectory

        self.get_logger().info('SUCCESS: Trajectory planned successfully!')
        self.get_logger().info(
            f'Trajectory points: {len(trajectory.points)}'
        )

        data = {
            'planning_group': response.group_name,
            'planning_time': response.planning_time,
            'joint_names': list(trajectory.joint_names),
            'points': []
        }

        for point in trajectory.points:
            data['points'].append({
                'positions': list(point.positions),
                'velocities': list(point.velocities),
                'accelerations': list(point.accelerations),
                'effort': list(point.effort),
                'time_from_start': {
                    'sec': point.time_from_start.sec,
                    'nanosec': point.time_from_start.nanosec
                }
            })

        output_path = Path('/workspace/planned_trajectory.json')

        with output_path.open('w') as file:
            json.dump(data, file, indent=4)

        self.get_logger().info(f'Trajectory saved to: {output_path}')
        self.get_logger().info('Execution was NOT requested.')


def main():
    rclpy.init()
    node = MoveItPlanningTest()

    try:
        node.test_planning()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
