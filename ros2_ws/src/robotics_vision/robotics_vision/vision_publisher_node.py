import rclpy
from rclpy.node import Node

from robotics_interfaces.msg import Detection, DetectionArray
from geometry_msgs.msg import Pose

from robotics_application.vision.vision_simulator import VisionSimulator


class VisionPublisherNode(Node):
    def __init__(self):
        super().__init__("vision_publisher_node")

        self.vision = VisionSimulator()

        self.publisher = self.create_publisher(
            DetectionArray,
            "/vision/detections",
            10,
        )

        self.timer = self.create_timer(1.0, self.publish_detections)

        self.get_logger().info("Vision Publisher Node started")

    def publish_detections(self):
        detections = self.vision.generate_detections()

        message = DetectionArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "camera_frame"

        for item in detections:
            detection = Detection()

            detection.object_id = item["object_id"]

            detection.pose = Pose()
            detection.pose.position.x = item["position"]["x"]
            detection.pose.position.y = item["position"]["y"]
            detection.pose.position.z = item["position"]["z"]

            detection.pose.orientation.x = item["orientation"]["x"]
            detection.pose.orientation.y = item["orientation"]["y"]
            detection.pose.orientation.z = item["orientation"]["z"]
            detection.pose.orientation.w = item["orientation"]["w"]

            detection.confidence = item["confidence"]
            detection.valid = item["valid"]

            message.detections.append(detection)

        self.publisher.publish(message)

        self.get_logger().info(
            f"Published {len(message.detections)} object detections"
        )


def main(args=None):
    rclpy.init(args=args)

    node = VisionPublisherNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()