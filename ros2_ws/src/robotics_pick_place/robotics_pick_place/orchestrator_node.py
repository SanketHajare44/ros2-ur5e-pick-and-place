import json
import math
import threading
import time
from copy import deepcopy

import paho.mqtt.client as mqtt
import rclpy
from rclpy.signals import SignalHandlerOptions

from rclpy.node import Node
from robotics_interfaces.msg import DetectionArray

from robotics_application.pick_place.workflow import PickPlaceWorkflow
from robotics_application.pick_place.ur5e_motion import UR5eMotionInterface


class PickPlaceOrchestrator(Node):
    """
    ROS 2 node responsible for coordinating the pick-and-place operation.

    Responsibilities:
        1. Receive object detections from the vision pipeline.
        2. Validate object confidence, validity and reachability.
        3. Coordinate robot motion through a motion interface.
        4. Communicate with the gripper using MQTT.
        5. Verify successful grasp using gripper feedback.
        6. Retry missed grasps.
        7. Execute the complete pick-and-place workflow.

    Note:
        MockMotionInterface is currently used for robot movement.
        It must be replaced with a UR5e simulation motion adapter
        before claiming actual robot motion.
    """

    def __init__(self):
        """
        Initialize the orchestrator, its ROS 2 interfaces,
        MQTT connection, workflow manager and motion interface.

        Arguments:
            None.

        Returns:
            None.
        """

        super().__init__('pick_place_node')

        # --------------------------------------------------
        # Configuration parameters
        # --------------------------------------------------

        self.declare_parameter('mqtt_host', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('min_confidence', 0.80)
        self.declare_parameter('status_timeout', 2.0)

        # Maximum distance (metres) from the robot base that the
        # arm can reach. The UR5e reach is about 0.85 m.
        self.declare_parameter('max_reach', 0.85)

        # Height (metres) above the grasp pose used for pre-grasp.
        self.declare_parameter('approach_offset', 0.10)

        # Testing aid: number of grasp attempts that should be
        # simulated as missed grasps (0 = never miss).
        self.declare_parameter('simulate_missed_grasps', 0)
        self.declare_parameter('auto_start', False)
        self.auto_start = self.get_parameter('auto_start').value

        self.mqtt_host = self.get_parameter(
            'mqtt_host'
        ).value

        self.mqtt_port = self.get_parameter(
            'mqtt_port'
        ).value

        self.min_confidence = self.get_parameter(
            'min_confidence'
        ).value

        self.status_timeout = self.get_parameter(
            'status_timeout'
        ).value

        self.max_reach = self.get_parameter(
            'max_reach'
        ).value

        self.approach_offset = self.get_parameter(
            'approach_offset'
        ).value

        self.simulate_missed_grasps = self.get_parameter(
            'simulate_missed_grasps'
        ).value

        # --------------------------------------------------
        # Workflow and robot state
        # --------------------------------------------------

        self.current_detection = None

        self.workflow_active = False

        # Background robot-motion worker state.
        self.motion_lock = threading.Lock()
        self.motion_running = False
        self.motion_result = None
        self.motion_thread = None

        # Objects that were already handled (picked, or given up
        # on after the maximum grasp attempts).
        self.finished_ids = set()

        self.workflow = PickPlaceWorkflow(
            max_grasp_attempts=2
        )

        self.robot = UR5eMotionInterface()

        # --------------------------------------------------
        # MQTT feedback state
        # --------------------------------------------------

        self.gripper_status = {}

        self.gripper_status_received_at = None

        self.gripper_motion_seen = False

        self.gripper_command_sent = False

        # MQTT callbacks execute on a separate network thread.
        # This lock protects shared status data.
        self.status_lock = threading.Lock()

        # --------------------------------------------------
        # ROS 2 vision subscriber
        # --------------------------------------------------

        self.detection_subscriber = self.create_subscription(
            DetectionArray,
            '/vision/detections_base',
            self.detection_callback,
            10
        )

        # --------------------------------------------------
        # Workflow execution timer
        # --------------------------------------------------

        self.workflow_timer = self.create_timer(
            0.2,
            self.execute_workflow
        )

        # --------------------------------------------------
        # MQTT client initialization
        # --------------------------------------------------

        self.mqtt_client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id='pick_place_node'
        )

        self.mqtt_client.on_connect = self.on_mqtt_connect

        self.mqtt_client.on_message = self.on_mqtt_message

        try:
            self.mqtt_client.connect(
                self.mqtt_host,
                self.mqtt_port,
                60
            )

            self.mqtt_client.loop_start()

        except Exception as error:
            self.get_logger().error(
                f'MQTT connection failed: {error}'
            )

            raise

        self.get_logger().info(
            'Pick-and-Place Orchestrator initialized.'
        )

    # ======================================================
    # REACH CHECK
    # ======================================================

    def is_reachable(self, pose):
        """
        Check whether a pose is inside the robot's reach.

        The distance is measured from the robot base origin
        (the pose must already be expressed in base_link).

        Arguments:
            pose:
                geometry_msgs/Pose in the robot base frame.

        Returns:
            bool:
                True if the pose is within max_reach.
        """

        p = pose.position

        distance = math.sqrt(
            p.x ** 2 + p.y ** 2 + p.z ** 2
        )

        return distance <= self.max_reach

    # ======================================================
    # MQTT CALLBACKS
    # ======================================================

    def on_mqtt_connect(
        self,
        client,
        userdata,
        flags,
        reason_code,
        properties
    ):
        """
        Handle successful or failed MQTT broker connections.

        Subscribes to gripper status and error topics after
        establishing a successful connection.

        Arguments:
            client:
                Paho MQTT client instance.

            userdata:
                Optional application-specific user data.

            flags:
                MQTT connection response flags.

            reason_code:
                Indicates whether the connection succeeded.

            properties:
                MQTT 5 connection properties.

        Returns:
            None.
        """

        if reason_code == 0:

            client.subscribe('gripper/status')

            client.subscribe('gripper/error')

            self.get_logger().info(
                'Connected to MQTT broker.'
            )

        else:

            self.get_logger().error(
                f'MQTT connection failed: {reason_code}'
            )

    def on_mqtt_message(self, client, userdata, message):
        """
        Process incoming MQTT messages from the gripper.

        The status topic updates the latest gripper state.
        The error topic reports errors generated by the gripper.

        Arguments:
            client:
                Paho MQTT client instance.

            userdata:
                Optional application-specific user data.

            message:
                Incoming MQTT message containing its topic
                and serialized JSON payload.

        Returns:
            None.
        """

        try:

            payload = json.loads(
                message.payload.decode('utf-8')
            )

            if message.topic == 'gripper/status':

                with self.status_lock:

                    self.gripper_status = payload

                    self.gripper_status_received_at = (
                        time.monotonic()
                    )

                    if payload.get('is_moving') is True:
                        self.gripper_motion_seen = True

            elif message.topic == 'gripper/error':

                self.get_logger().error(
                    f'Gripper error: {payload}'
                )

        except (
            json.JSONDecodeError,
            UnicodeDecodeError
        ) as error:

            self.get_logger().error(
                f'Invalid MQTT message: {error}'
            )

    # ======================================================
    # VISION CALLBACK
    # ======================================================

    def detection_callback(self, msg):
        """
        Receive and validate object detections.

        Selects the first detection that:
            - Has not already been handled.
            - Is marked as valid.
            - Meets the minimum confidence threshold.
            - Is inside the robot's reach.

        A new workflow is started only when another workflow
        is not already active.

        Arguments:
            msg:
                DetectionArray ROS 2 message containing
                detected objects and their poses.

        Returns:
            None.
        """

        if self.workflow_active:
            return

        for detection in msg.detections:

            if detection.object_id in self.finished_ids:
                continue

            if not detection.valid:
                continue

            if detection.confidence < self.min_confidence:
                continue

            if not self.is_reachable(detection.pose):

                self.get_logger().warning(
                    f'{detection.object_id} is out of reach, '
                    f'skipping.',
                    throttle_duration_sec=5.0
                )

                continue

            self.current_detection = detection

            self.get_logger().info(
                f'Valid object detected: {detection.object_id} | '
                f'Confidence: {detection.confidence:.2f} | '
                f'Base position: '
                f'({detection.pose.position.x:.2f}, '
                f'{detection.pose.position.y:.2f}, '
                f'{detection.pose.position.z:.2f})'
            )

            if not self.auto_start:
                self.get_logger().warning(
                    'Valid detection received. Automatic pick-and-place '
                    'is disabled (auto_start=false). Robot will remain idle.'
                )
                return

            self.start_pick_place(detection)

            return

    # ======================================================
    # WORKFLOW INITIALIZATION
    # ======================================================

    def start_pick_place(self, detection):
        """
        Initialize a new pick-and-place operation.

        Resets command tracking and starts the workflow
        using the selected object's identifier.

        Arguments:
            detection:
                Validated detection message containing the
                object identifier and its pose.

        Returns:
            None.
        """

        try:

            self.workflow.start(
                detection.object_id
            )

            self.gripper_command_sent = False

            self.workflow_active = True

            self.get_logger().info(
                f'Starting pick-and-place for '
                f'{detection.object_id}'
            )

        except RuntimeError as error:

            self.get_logger().error(
                f'Could not start workflow: {error}'
            )

    # ======================================================
    # MQTT COMMAND PUBLISHING
    # ======================================================

    def send_gripper_command(
        self,
        close=False,
        open_=False,
        object_present=False
    ):
        """
        Publish a gripper operation command over MQTT.

        The gripper node receives the command and executes
        the corresponding simulated actuator operation.

        Arguments:
            close:
                True requests the gripper to close.

            open_:
                True requests the gripper to open.

            object_present:
                Simulated object-presence input used by
                the gripper simulator to determine whether
                a grasp should succeed.

        Returns:
            bool:
                True if MQTT accepted the message for
                publishing; False if publishing failed.

        Note:
            Successful publishing does not guarantee that
            the gripper completed the requested operation.
            Completion must be verified through status feedback.
        """

        payload = {
            'close': close,
            'open': open_,
            'object_present': object_present
        }

        result = self.mqtt_client.publish(
            'gripper/commands',
            json.dumps(payload),
            qos=1
        )

        if result.rc != mqtt.MQTT_ERR_SUCCESS:

            self.get_logger().error(
                'Failed to publish gripper command.'
            )

            return False

        self.get_logger().info(
            f'Gripper command published: {payload}'
        )

        return True

    # ======================================================
    # GRIPPER STATUS MANAGEMENT
    # ======================================================

    def reset_gripper_feedback(self):
        """
        Reset feedback tracking before issuing a new command.

        This prevents status messages received before the
        current operation from being treated as its result.

        Arguments:
            None.

        Returns:
            None.
        """

        with self.status_lock:

            self.gripper_status_received_at = None

            self.gripper_motion_seen = False

    def get_gripper_feedback(self):
        """
        Retrieve a thread-safe snapshot of the latest
        gripper feedback.

        Arguments:
            None.

        Returns:
            tuple:
                status:
                    Latest gripper status dictionary.

                received_at:
                    Monotonic timestamp of the latest status.

                motion_seen:
                    Indicates whether movement was observed.
        """

        with self.status_lock:

            return (
                self.gripper_status.copy(),
                self.gripper_status_received_at,
                self.gripper_motion_seen
            )

    def gripper_operation_completed(self, expected_state):
        """
        Check whether the latest gripper feedback confirms
        completion of the requested operation.

        The method requires:
            - A status message received after the command.
            - Observed gripper movement.
            - No current gripper movement.
            - The expected final open/closed state.
            - A status message within the configured timeout.

        Arguments:
            expected_state:
                Expected final gripper state.

                True means fully open.
                False means fully closed.

        Returns:
            bool:
                True when the operation is confirmed complete.
                False while waiting for valid completion feedback.
        """

        status, received_at, motion_seen = (
            self.get_gripper_feedback()
        )

        if received_at is None:
            return False

        status_age = time.monotonic() - received_at

        if status_age > self.status_timeout:
            self.get_logger().warning(
                'Gripper status is stale. Waiting for fresh feedback.'
            )
            return False

        if not motion_seen:
            return False

        if status.get('is_moving', True):
            return False

        return status.get('gripper_open', False) == expected_state

    def run_motion_async(self, motion_action):
        """Run one robot motion without blocking the workflow timer."""

        with self.motion_lock:

            if self.motion_running:
                return None

            if self.motion_result is not None:
                result = self.motion_result
                self.motion_result = None
                return result

            self.motion_running = True

        def worker():
            try:
                result = bool(motion_action())
            except Exception as error:
                self.get_logger().error(
                    f'Robot motion failed with exception: {error}'
                )
                result = False

            with self.motion_lock:
                self.motion_result = result
                self.motion_running = False

        self.motion_thread = threading.Thread(
            target=worker,
            daemon=True
        )
        self.motion_thread.start()

        return None

    # ======================================================
    # WORKFLOW EXECUTION
    # ======================================================

    def execute_workflow(self):
        """
        Execute one step of the pick-and-place state machine.

        Called periodically by the ROS 2 timer.

        Each invocation performs only the action associated
        with the current workflow state. Long-running gripper
        operations are handled asynchronously through MQTT
        status feedback.

        Arguments:
            None.

        Returns:
            None.

        Workflow:
            VALIDATE
                |
            PRE_GRASP
                |
            GRASP
                |
            CLOSE
                |
            VERIFY_GRIP
                |
            LIFT
                |
            PLACE
                |
            OPEN
                |
            RETREAT
                |
            COMPLETED

        A missed grasp follows:
            VERIFY_GRIP -> RETRY_OPEN -> GRASP
        """

        if not self.workflow_active:
            return

        state = self.workflow.state

        # --------------------------------------------------
        # 1. VALIDATE
        # --------------------------------------------------

        if state.value == 'VALIDATE':

            detection = self.current_detection

            if detection is None or not detection.valid:

                self.get_logger().error(
                    'Detection validation failed.'
                )

                self.workflow_active = False

                return

            if detection.confidence < self.min_confidence:

                self.get_logger().error(
                    'Detection confidence is below threshold.'
                )

                self.workflow_active = False

                return

            if not self.is_reachable(detection.pose):

                self.get_logger().error(
                    'Detection is out of reach.'
                )

                self.workflow_active = False

                return

            self.workflow.validation_passed()

        # --------------------------------------------------
        # 2. HOME
        # --------------------------------------------------

        elif state.value == 'HOME':

            result = self.run_motion_async(
                self.robot.move_home
            )

            if result is True:
                self.workflow.home_reached()

            elif result is False:
                self.get_logger().error(
                    'Failed to move robot to Home. Stopping workflow.'
                )
                self.workflow_active = False

        # --------------------------------------------------
        # 3. PRE_GRASP
        # --------------------------------------------------

        elif state.value == 'PRE_GRASP':

            # The pre-grasp pose is above the object by the
            # approach offset; the arm then descends to GRASP.
            pre_grasp_pose = deepcopy(
                self.current_detection.pose
            )

            pre_grasp_pose.position.z += self.approach_offset

            result = self.run_motion_async(
                lambda: self.robot.move_to_pre_grasp(
                    pre_grasp_pose
                )
            )

            if result is True:
                self.workflow.pre_grasp_reached()

            elif result is False:
                self.get_logger().error(
                    'Failed to reach Pre-Grasp position. Stopping workflow.'
                )
                self.workflow_active = False

        # --------------------------------------------------
        # 3. GRASP
        # --------------------------------------------------

        elif state.value == 'GRASP':

            pose = self.current_detection.pose

            result = self.run_motion_async(
                lambda: self.robot.move_to_grasp(pose)
            )

            if result is True:
                self.workflow.grasp_reached()

            elif result is False:
                self.get_logger().error(
                    'Failed to reach Grasp position. Stopping workflow.'
                )
                self.workflow_active = False

        # --------------------------------------------------
        # 4. CLOSE
        # --------------------------------------------------

        elif state.value == 'CLOSE':

            self.reset_gripper_feedback()

            # object_present is False for the first
            # `simulate_missed_grasps` attempts, which lets us
            # test the missed-grasp retry path.
            success = self.send_gripper_command(
                close=True,
                object_present=(
                    self.workflow.grasp_attempts
                    > self.simulate_missed_grasps
                )
            )

            if success:

                self.workflow.close_command_sent()

        # --------------------------------------------------
        # 5. VERIFY_GRIP
        # --------------------------------------------------

        elif state.value == 'VERIFY_GRIP':

            if not self.gripper_operation_completed(
                expected_state=False
            ):
                return

            status, _, _ = self.get_gripper_feedback()

            part_gripped = status.get(
                'part_gripped',
                False
            )

            result = self.workflow.verify_grip(
                part_gripped
            )

            if result == 'grasp_success':

                self.get_logger().info(
                    'Object successfully grasped.'
                )

            elif result == 'retry':

                self.get_logger().warning(
                    'Grasp failed. Preparing to retry.'
                )

                self.gripper_command_sent = False

            elif result == 'grasp_failed':

                self.get_logger().error(
                    'Grasp failed after maximum attempts.'
                )

                self.finished_ids.add(
                    self.current_detection.object_id
                )

                self.workflow_active = False

        # --------------------------------------------------
        # 6. RETRY_OPEN
        # --------------------------------------------------

        elif state.value == 'RETRY_OPEN':

            if not self.gripper_command_sent:

                self.reset_gripper_feedback()

                success = self.send_gripper_command(
                    open_=True
                )

                if success:

                    self.gripper_command_sent = True

                return

            if not self.gripper_operation_completed(
                expected_state=True
            ):
                return

            self.gripper_command_sent = False

            self.workflow.retry_open_completed()

            self.get_logger().info(
                'Gripper reopened. Retrying grasp.'
            )

        # --------------------------------------------------
        # 7. LIFT
        # --------------------------------------------------

        elif state.value == 'LIFT':

            result = self.run_motion_async(
                self.robot.lift_object
            )

            if result is True:
                self.workflow.lift_completed()

            elif result is False:
                self.get_logger().error(
                    'Failed to lift object. Stopping workflow.'
                )
                self.workflow_active = False

        # --------------------------------------------------
        # 8. PLACE
        # --------------------------------------------------

        elif state.value == 'PLACE':

            result = self.run_motion_async(
                self.robot.move_to_place
            )

            if result is True:
                self.workflow.place_reached()

            elif result is False:
                self.get_logger().error(
                    'Failed to reach Place position. Stopping workflow.'
                )
                self.workflow_active = False

        # --------------------------------------------------
        # 9. OPEN
        # --------------------------------------------------

        elif state.value == 'OPEN':

            if not self.gripper_command_sent:

                self.reset_gripper_feedback()

                success = self.send_gripper_command(
                    open_=True
                )

                if success:

                    self.gripper_command_sent = True

                return

            if not self.gripper_operation_completed(
                expected_state=True
            ):
                return

            self.gripper_command_sent = False

            self.workflow.open_command_sent()

            self.get_logger().info(
                'Gripper opened successfully.'
            )

        # --------------------------------------------------
        # 10. RETREAT
        # --------------------------------------------------

        elif state.value == 'RETREAT':

            result = self.run_motion_async(
                self.robot.retreat
            )

            if result is True:
                self.workflow.retreat_completed()

                self.finished_ids.add(
                    self.current_detection.object_id
                )

                self.workflow_active = False

                self.get_logger().info(
                    'Pick-and-place operation completed successfully.'
                )

            elif result is False:
                self.get_logger().error(
                    'Failed to retreat. Stopping workflow.'
                )
                self.workflow_active = False

    # ======================================================
    # NODE CLEANUP
    # ======================================================

    def destroy_node(self):
        """
        Release resources when the ROS 2 node shuts down.

        Stops the MQTT network loop, disconnects from the
        broker and then destroys the ROS 2 node.

        Arguments:
            None.

        Returns:
            None.
        """

        if self.motion_thread and self.motion_thread.is_alive():
            self.get_logger().warning(
                'Waiting for active robot motion to finish before shutdown.'
            )

            while self.motion_thread.is_alive():
                self.motion_thread.join(timeout=1.0)

        self.robot.close()

        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()

        super().destroy_node()


# ==========================================================
# APPLICATION ENTRY POINT
# ==========================================================

def main(args=None):
    """
    Initialize ROS 2 and run the pick-and-place orchestrator.

    Arguments:
        args:
            Optional command-line arguments passed to ROS 2.

    Returns:
        None.
    """

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    node = PickPlaceOrchestrator()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()