import rclpy
from rclpy.node import Node

from robotics_interfaces.msg import DetectionArray
from geometry_msgs.msg import PoseStamped

from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs
import copy


class DetectionTransformerNode(Node):

    def __init__(self):
        super().__init__("detection_transformer_node")

        self.target_frame = "base_link"

        # TF2 buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Subscribe to camera-frame detections
        self.subscription = self.create_subscription(
            DetectionArray,
            "/vision/detections",
            self.transform_detections,
            10
        )

        # Publish robot-base-frame detections
        self.publisher = self.create_publisher(
            DetectionArray,
            "/vision/detections_base",
            10
        )

        self.get_logger().info(
            "Detection Transformer Node started"
        )

    
    def transform_detections(self, msg):

        self.get_logger().info(
            f"Received {len(msg.detections)} detections "
            f"from frame: {msg.header.frame_id}"
        )

        transformed_array = DetectionArray()

        transformed_array.header = copy.deepcopy(msg.header)
        transformed_array.header.frame_id = self.target_frame

        for detection in msg.detections:

            pose_stamped = PoseStamped()
            pose_stamped.header = copy.deepcopy(msg.header)
            pose_stamped.pose = detection.pose

            try:
                self.get_logger().info(
                    f"Transforming object: {detection.object_id}"
                )

                transformed_pose = self.tf_buffer.transform(
                    pose_stamped,
                    self.target_frame,
                    timeout=rclpy.duration.Duration(seconds=2.0)
                )

                detection_result = type(detection)()
                detection_result.object_id = detection.object_id
                detection_result.pose = transformed_pose.pose
                detection_result.confidence = detection.confidence
                detection_result.valid = detection.valid

                transformed_array.detections.append(detection_result)

                self.get_logger().info(
                    f"Transformed {detection.object_id}: "
                    f"Z={transformed_pose.pose.position.z:.2f}"
                )

            except TransformException as error:
                self.get_logger().error(
                    f"Transform failed for {detection.object_id}: {error}"
                )

        if transformed_array.detections:
            self.publisher.publish(transformed_array)

            self.get_logger().info(
                f"Published {len(transformed_array.detections)} "
                f"transformed detections"
            )
        else:
            self.get_logger().warning(
                "No detections could be transformed"
            )

def main(args=None):

    rclpy.init(args=args)

    node = DetectionTransformerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()