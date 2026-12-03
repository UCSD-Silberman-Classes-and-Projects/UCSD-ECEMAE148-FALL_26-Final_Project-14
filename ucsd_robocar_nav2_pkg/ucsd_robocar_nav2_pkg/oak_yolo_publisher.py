
#!/usr/bin/env python3

import os

import depthai as dai
import rclpy

from rclpy.node import Node
from vision_msgs.msg import (
    Detection2DArray,
    Detection2D,
    ObjectHypothesisWithPose,
)


CLASS_NAMES = [
    "upright_cone",  # Class 0
    "fallen_cone",   # Class 1
    "golf_ball",     # Class 2
]

IMAGE_WIDTH = 640
IMAGE_HEIGHT = 640


class OakYoloPublisher(Node):

    def __init__(self):
        super().__init__("oak_yolo_publisher")

        self.declare_parameter(
            "model_path",
            "/home/projects/walle/models/best.rvc2.tar.xz"
        )

        self.declare_parameter(
            "detection_topic",
            "/walle/detections"
        )

        self.declare_parameter(
            "confidence_threshold",
            0.60
        )

        self.model_path = self.get_parameter(
            "model_path"
        ).value

        self.detection_topic = self.get_parameter(
            "detection_topic"
        ).value

        self.confidence_threshold = float(
            self.get_parameter(
                "confidence_threshold"
            ).value
        )

        self.publisher = self.create_publisher(
            Detection2DArray,
            self.detection_topic,
            10
        )

        self.get_logger().info(
            f"Detection publisher initialized: "
            f"{self.detection_topic}"
        )

    def publish_detections(self, oak_detections):

        ros_array = Detection2DArray()

        ros_array.header.stamp = (
            self.get_clock().now().to_msg()
        )

        ros_array.header.frame_id = "oak_rgb_camera"

        for detection in oak_detections.detections:

            class_id = int(detection.label)
            confidence = float(detection.confidence)

            node.get_logger().info(
                f"RAW YOLO OUTPUT: "
                f"class_id={class_id}, "
                f"confidence={confidence:.3f}, "
                f"expected_class={CLASS_NAMES[class_id] if 0 <= class_id < len(CLASS_NAMES) else 'unknown'}"
            )

            if confidence < self.confidence_threshold:
                continue

            if class_id < 0 or class_id >= len(CLASS_NAMES):
                continue

            # Convert DepthAI normalized bounding box
            # coordinates into 640 x 640 image coordinates.

            xmin = float(detection.xmin) * IMAGE_WIDTH
            xmax = float(detection.xmax) * IMAGE_WIDTH

            ymin = float(detection.ymin) * IMAGE_HEIGHT
            ymax = float(detection.ymax) * IMAGE_HEIGHT

            ros_detection = Detection2D()

            ros_detection.header = ros_array.header

            # Bounding box center
            ros_detection.bbox.center.position.x = (
                xmin + xmax
            ) / 2.0

            ros_detection.bbox.center.position.y = (
                ymin + ymax
            ) / 2.0

            ros_detection.bbox.size_x = xmax - xmin
            ros_detection.bbox.size_y = ymax - ymin

            # Classification result
            result = ObjectHypothesisWithPose()

            result.hypothesis.class_id = str(class_id)
            result.hypothesis.score = confidence

            ros_detection.results.append(result)

            ros_array.detections.append(ros_detection)

            self.get_logger().info(
                f"Detected {CLASS_NAMES[class_id]} "
                f"(confidence={confidence:.2f})"
            )

        self.publisher.publish(ros_array)


def main(args=None):

    rclpy.init(args=args)

    node = OakYoloPublisher()

    pipeline = None

    try:

        # Verify model archive exists
        if not os.path.isfile(node.model_path):
            raise FileNotFoundError(
                f"Model archive not found: {node.model_path}"
            )

        node.get_logger().info(
            f"Loading model: {node.model_path}"
        )

        # Load the compiled RVC2 model archive
        archive = dai.NNArchive(node.model_path)

        # Create DepthAI pipeline
        pipeline = dai.Pipeline()

        # Initialize OAK-D RGB camera
        camera = pipeline.create(
            dai.node.Camera
        ).build(
            dai.CameraBoardSocket.CAM_A
        )

        # Create on-device YOLO inference and detection parser.
        # The archive contains the YOLOv8 parser configuration.
        detection_node = pipeline.create(
            dai.node.DetectionNetwork
        ).build(
            camera,
            archive,
            fps=15.0,
        )

        detection_node.setConfidenceThreshold(
            node.confidence_threshold
        )

        detection_node.input.setBlocking(False)

        # Retrieve detection results from the camera
        detection_queue = (
            detection_node.out.createOutputQueue(
                maxSize=4,
                blocking=False
            )
        )

        node.get_logger().info(
            "Starting OAK-D inference pipeline..."
        )

        pipeline.start()

        node.get_logger().info(
            "OAK-D YOLO inference is running."
        )

        node.get_logger().info(
            f"Publishing detections to {node.detection_topic}"
        )

        # Main loop
        while pipeline.isRunning() and rclpy.ok():

            if detection_queue.has():

                oak_detections = detection_queue.get()

                node.publish_detections(oak_detections)

            rclpy.spin_once(
                node,
                timeout_sec=0.001
            )

    except KeyboardInterrupt:

        node.get_logger().info(
            "Stopping OAK-D YOLO publisher."
        )

    except Exception as error:

        node.get_logger().error(
            f"Publisher error: {error}"
        )

        raise

    finally:

        if pipeline is not None:
            pipeline.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
