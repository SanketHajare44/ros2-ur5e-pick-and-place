import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
    RobotState,
)
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory


from robotics_application.pick_place.motion_interface import MotionInterface


class UR5eMotionInterface(MotionInterface):

    def __init__(
        self,
        place_x=0.40,
        place_y=-0.30,
        place_z=0.20,
        lift_offset=0.15,
        retreat_offset=0.10,
    ):
        if not rclpy.ok():
            raise RuntimeError('ROS 2 must be initialized first.')

        self.context = rclpy.context.Context()
        self.context.init()

        self.node = Node(
            'ur5e_motion_interface',
            context=self.context
        )

        self.planning_client = self.node.create_client(
            GetMotionPlan,
            '/plan_kinematic_path'
        )

        self.execution_client = ActionClient(
            self.node,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        self.place_x = float(place_x)
        self.place_y = float(place_y)
        self.place_z = float(place_z)
        self.lift_offset = float(lift_offset)
        self.retreat_offset = float(retreat_offset)

        self.grasp_pose = None
        self.place_pose = None

        self.current_joint_state = None
        self.current_joint_state_time = None
        self.joint_lock = threading.Lock()

        self.joint_subscription = self.node.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            10
        )

        self.executor = MultiThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

        self.executor_thread = threading.Thread(
            target=self.executor.spin,
            daemon=True
        )
        self.executor_thread.start()

        self.node.get_logger().info(
            'UR5e Motion Interface initialized.'
        )

    def _joint_state_callback(self, msg):
        with self.joint_lock:
            self.current_joint_state = msg
            self.current_joint_state_time = time.monotonic()


    def move_home(self):
        """Move the UR5e to its SRDF-defined Home configuration."""

        home_positions = {
            "shoulder_pan_joint": 0.0,
            "shoulder_lift_joint": -1.5707,
            "elbow_joint": 0.0,
            "wrist_1_joint": 0.0,
            "wrist_2_joint": 0.0,
            "wrist_3_joint": 0.0,
        }

        self.node.get_logger().info(
            'Planning motion to UR5e Home configuration.'
        )

        trajectory = self._plan_to_joint_positions(home_positions)

        if trajectory is None:
            return False

        return self._execute_trajectory(trajectory)

    def move_to_pre_grasp(self, pose):
        """Move above the detected object."""

        self.node.get_logger().info("Moving to pre-grasp pose.")

        trajectory = self._plan_to_pose(pose)

        if trajectory is None:
            return False

        return self._execute_trajectory(trajectory)

    def move_to_grasp(self, pose):
        """Move to the detected object and retain its pose."""

        self.node.get_logger().info("Moving to grasp pose.")

        trajectory = self._plan_to_pose(pose)

        if trajectory is None:
            return False

        if not self._execute_trajectory(trajectory):
            return False

        self.grasp_pose = pose
        return True

    def lift_object(self):
        """Lift the successfully grasped object."""

        if self.grasp_pose is None:
            self.node.get_logger().error(
                'Cannot lift: grasp pose is unavailable.'
            )
            return False

        lift_pose = type(self.grasp_pose)()
        lift_pose.position.x = self.grasp_pose.position.x
        lift_pose.position.y = self.grasp_pose.position.y
        lift_pose.position.z = (
            self.grasp_pose.position.z + self.lift_offset
        )
        lift_pose.orientation = self.grasp_pose.orientation

        self.node.get_logger().info(
            'Planning object lift.'
        )

        trajectory = self._plan_to_pose(lift_pose)

        if trajectory is None:
            return False

        return self._execute_trajectory(trajectory)

    def move_to_place(self):
        """Move the grasped object to the configured drop-off pose."""

        if self.grasp_pose is None:
            self.node.get_logger().error(
                'Cannot place: grasp pose is unavailable.'
            )
            return False

        self.place_pose = type(self.grasp_pose)()
        self.place_pose.position.x = self.place_x
        self.place_pose.position.y = self.place_y
        self.place_pose.position.z = self.place_z
        self.place_pose.orientation = self.grasp_pose.orientation

        self.node.get_logger().info(
            f'Moving to drop-off position: '
            f'({self.place_x}, {self.place_y}, {self.place_z})'
        )

        trajectory = self._plan_to_pose(self.place_pose)

        if trajectory is None:
            return False

        return self._execute_trajectory(trajectory)

    def retreat(self):
        """Move upward from the drop-off position."""

        if self.place_pose is None:
            self.node.get_logger().error(
                'Cannot retreat: place pose is unavailable.'
            )
            return False

        retreat_pose = type(self.place_pose)()
        retreat_pose.position.x = self.place_pose.position.x
        retreat_pose.position.y = self.place_pose.position.y
        retreat_pose.position.z = (
            self.place_pose.position.z + self.retreat_offset
        )
        retreat_pose.orientation = self.place_pose.orientation

        self.node.get_logger().info(
            'Retreating from drop-off position.'
        )

        trajectory = self._plan_to_pose(retreat_pose)

        if trajectory is None:
            return False

        return self._execute_trajectory(trajectory)

    def _plan_to_pose(self, pose):

        if not self.planning_client.wait_for_service(timeout_sec=10.0):
            self.node.get_logger().error(
                'MoveIt planning service unavailable.'
            )
            return None

        with self.joint_lock:
            joint_state = self.current_joint_state

        if joint_state is None:
            self.node.get_logger().error(
                'Current joint state unavailable.'
            )
            return None

        request = GetMotionPlan.Request()
        plan = MotionPlanRequest()

        plan.group_name = 'ur_manipulator'
        plan.pipeline_id = 'ompl'
        plan.num_planning_attempts = 5
        plan.allowed_planning_time = 5.0
        plan.max_velocity_scaling_factor = 0.1
        plan.max_acceleration_scaling_factor = 0.1

        plan.start_state = RobotState()
        plan.start_state.joint_state = joint_state
        plan.start_state.is_diff = False

        constraints = Constraints()

        position = PositionConstraint()
        position.header.frame_id = 'base_link'
        position.header.stamp = self.node.get_clock().now().to_msg()
        position.link_name = 'tool0'
        position.weight = 1.0

        region = SolidPrimitive()
        region.type = SolidPrimitive.SPHERE
        region.dimensions = [0.01]

        region_pose = type(pose)()
        region_pose.position = pose.position
        region_pose.orientation.w = 1.0

        volume = BoundingVolume()
        volume.primitives.append(region)
        volume.primitive_poses.append(region_pose)

        position.constraint_region = volume
        constraints.position_constraints.append(position)

        orientation = OrientationConstraint()
        orientation.header.frame_id = 'base_link'
        orientation.header.stamp = position.header.stamp
        orientation.link_name = 'tool0'
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = 0.05
        orientation.absolute_y_axis_tolerance = 0.05
        orientation.absolute_z_axis_tolerance = 0.05
        orientation.weight = 1.0

        constraints.orientation_constraints.append(orientation)
        plan.goal_constraints.append(constraints)
        request.motion_plan_request = plan

        completed = threading.Event()
        result = {}

        future = self.planning_client.call_async(request)

        def planning_done(future):
            try:
                result['response'] = future.result()
            except Exception as error:
                result['error'] = error
            finally:
                completed.set()

        future.add_done_callback(planning_done)

        if not completed.wait(timeout=15.0):
            self.node.get_logger().error(
                'MoveIt planning request timed out.'
            )
            return None

        if 'error' in result:
            self.node.get_logger().error(
                f'MoveIt planning failed: {result["error"]}'
            )
            return None

        response = result.get('response')

        if response is None:
            self.node.get_logger().error(
                'MoveIt returned an empty planning response.'
            )
            return None

        motion_response = response.motion_plan_response

        if motion_response.error_code.val != 1:
            self.node.get_logger().error(
                f'MoveIt planning failed with error code: '
                f'{motion_response.error_code.val}'
            )
            return None

        self.node.get_logger().info(
            f'Trajectory planned with '
            f'{len(motion_response.trajectory.joint_trajectory.points)} points.'
        )

        return motion_response.trajectory.joint_trajectory

    def _plan_to_joint_positions(self, joint_positions):

        if not self.planning_client.wait_for_service(timeout_sec=10.0):
            self.node.get_logger().error(
                'MoveIt planning service unavailable.'
            )
            return None

        with self.joint_lock:
            joint_state = self.current_joint_state

        if joint_state is None:
            self.node.get_logger().error(
                'Current joint state unavailable.'
            )
            return None

        request = GetMotionPlan.Request()
        plan = MotionPlanRequest()

        plan.group_name = 'ur_manipulator'
        plan.pipeline_id = 'ompl'
        plan.num_planning_attempts = 5
        plan.allowed_planning_time = 5.0
        plan.max_velocity_scaling_factor = 0.1
        plan.max_acceleration_scaling_factor = 0.1

        plan.start_state = RobotState()
        plan.start_state.joint_state = joint_state

        constraints = Constraints()

        for joint_name, target_position in joint_positions.items():
            constraint = JointConstraint()
            constraint.joint_name = joint_name
            constraint.position = target_position
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)

        plan.goal_constraints.append(constraints)
        request.motion_plan_request = plan

        completed = threading.Event()
        result = {}

        future = self.planning_client.call_async(request)

        def planning_done(future):
            try:
                result['response'] = future.result()
            except Exception as error:
                result['error'] = error
            finally:
                completed.set()

        future.add_done_callback(planning_done)

        if not completed.wait(timeout=15.0):
            self.node.get_logger().error(
                'Joint-space planning timed out.'
            )
            return None

        if 'error' in result:
            self.node.get_logger().error(str(result['error']))
            return None

        response = result.get('response')

        if response is None:
            return None

        motion_response = response.motion_plan_response

        if motion_response.error_code.val != 1:
            self.node.get_logger().error(
                f'Joint-space planning failed: '
                f'{motion_response.error_code.val}'
            )
            return None

        self.node.get_logger().info(
            'Home trajectory planned successfully.'
        )

        return motion_response.trajectory.joint_trajectory

    def _validate_trajectory_start(self, trajectory):
        """Reject execution if the robot state is stale or mismatched."""

        if not trajectory.points:
            self.node.get_logger().error(
                'Trajectory has no points.'
            )
            return False

        with self.joint_lock:
            joint_state = self.current_joint_state
            state_time = self.current_joint_state_time

        if joint_state is None or state_time is None:
            self.node.get_logger().error(
                'Current joint state unavailable.'
            )
            return False

        state_age = time.monotonic() - state_time

        if state_age > 1.0:
            self.node.get_logger().error(
                f'Joint state is stale ({state_age:.2f}s old).'
            )
            return False

        current_positions = dict(
            zip(joint_state.name, joint_state.position)
        )

        trajectory_names = trajectory.joint_names
        start_positions = trajectory.points[0].positions

        if len(trajectory_names) != len(start_positions):
            self.node.get_logger().error(
                'Trajectory joint names and positions do not match.'
            )
            return False

        tolerance = 0.02

        for joint_name, planned_position in zip(
            trajectory_names, start_positions
        ):
            if joint_name not in current_positions:
                self.node.get_logger().error(
                    f'Joint state missing: {joint_name}'
                )
                return False

            current_position = current_positions[joint_name]
            difference = abs(current_position - planned_position)

            if difference > tolerance:
                self.node.get_logger().error(
                    f'Start position mismatch for {joint_name}: '
                    f'current={current_position:.4f}, '
                    f'planned={planned_position:.4f}, '
                    f'difference={difference:.4f} rad.'
                )
                return False

        self.node.get_logger().info(
            'Trajectory start-state validation passed.'
        )
        return True

    def _execute_trajectory(self, trajectory):

        if not self._validate_trajectory_start(trajectory):
            self.node.get_logger().error(
                'Trajectory execution blocked by safety validation.'
            )
            return False

        if not self.execution_client.wait_for_server(timeout_sec=10.0):
            self.node.get_logger().error(
                'Trajectory controller unavailable.'
            )
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        future = self.execution_client.send_goal_async(goal)
        completed = threading.Event()
        result = {}

        def goal_done(future):
            try:
                result['handle'] = future.result()
            except Exception as error:
                result['error'] = error
            finally:
                completed.set()

        future.add_done_callback(goal_done)

        if not completed.wait(timeout=10.0):
            self.node.get_logger().error(
                'Trajectory goal submission timed out.'
            )
            return False

        if 'error' in result:
            self.node.get_logger().error(str(result['error']))
            return False

        goal_handle = result['handle']

        if not goal_handle.accepted:
            self.node.get_logger().error(
                'Trajectory rejected by controller.'
            )
            return False

        self.node.get_logger().info(
            'Trajectory accepted. Executing...'
        )

        result_future = goal_handle.get_result_async()
        completed.clear()
        result.clear()

        def execution_done(future):
            try:
                result['response'] = future.result()
            except Exception as error:
                result['error'] = error
            finally:
                completed.set()

        result_future.add_done_callback(execution_done)

        if not completed.wait(timeout=30.0):
            self.node.get_logger().error(
                'Execution timed out. Cancelling trajectory.'
            )

            cancel_future = goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda future: self.node.get_logger().warning(
                    'Trajectory cancellation requested.'
                )
            )
            return False

        if 'error' in result:
            self.node.get_logger().error(str(result['error']))
            return False

        response = result['response'].result

        if response.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.node.get_logger().error(
                f'Controller execution failed: {response.error_string}'
            )
            return False

        self.node.get_logger().info(
            'Trajectory executed successfully.'
        )
        return True

    def close(self):
        """Stop the adapter executor and release its ROS resources."""

        if getattr(self, '_closed', False):
            return

        self._closed = True

        self.node.get_logger().info(
            'Shutting down UR5e motion executor...'
        )

        self.executor.shutdown(timeout_sec=10.0)
        self.executor_thread.join(timeout=10.0)

        if self.executor_thread.is_alive():
            self.context.shutdown()
            self.executor_thread.join(timeout=5.0)

        if self.executor_thread.is_alive():
            raise RuntimeError(
                'UR5e motion executor thread did not stop.'
            )

        self.executor.remove_node(self.node)
        self.node.destroy_node()

        if self.context.ok():
            self.context.shutdown()

        print('UR5e motion adapter closed successfully.')
