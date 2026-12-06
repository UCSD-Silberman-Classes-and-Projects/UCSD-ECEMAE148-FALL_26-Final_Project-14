
#!/usr/bin/env python3

import os
import csv
import json
import time
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from vision_msgs.msg import Detection2DArray


# YOLO class IDs from config.json
# Grid values:
# 0 = no object / unvisited
# 1 = upright cone
# 2 = fallen cone
# 3 = golf ball

CLASS_ID_TO_GRID = {
    "0": 1,
    "upright_cone": 1,
    "1": 2,
    "fallen_cone": 2,
    "2": 3,
    "golf_ball": 3,
}

# Fallen cone > golf ball > upright cone
PRIORITY = {
    0: 0,
    1: 1,
    3: 2,
    2: 3,
}


class FieldGridMapper(Node):

    def __init__(self):
        super().__init__("field_grid_mapper")

        # Parameters
        self.declare_parameter("imu_topic", "/oak/imu/data")
        self.declare_parameter("detection_topic", "/walle/detections")
        self.declare_parameter("speed_mps", 0.5)
        self.declare_parameter("cell_size", 1.0)
        self.declare_parameter("confidence_threshold", 0.60)

        # Based on the current IMU mounting-orientation hypothesis:
        # Y is the vertical axis
        self.declare_parameter("gyro_axis", "y")
        self.declare_parameter("gyro_sign", 1.0)

        self.declare_parameter("calibration_seconds", 2.0)

        self.imu_topic = self.get_parameter("imu_topic").value
        self.detection_topic = self.get_parameter("detection_topic").value

        self.speed = float(self.get_parameter("speed_mps").value)
        self.cell_size = float(self.get_parameter("cell_size").value)

        self.confidence_threshold = float(
            self.get_parameter("confidence_threshold").value
        )

        self.gyro_axis = self.get_parameter("gyro_axis").value
        self.gyro_sign = float(self.get_parameter("gyro_sign").value)

        self.calibration_seconds = float(
            self.get_parameter("calibration_seconds").value
        )

        if self.speed < 0 or self.cell_size <= 0:
            raise ValueError(
                "Speed must be nonnegative and cell size positive."
            )

        if self.gyro_axis not in ("x", "y", "z"):
            raise ValueError("gyro_axis must be x, y, or z.")

        if self.gyro_sign not in (-1.0, 1.0):
            raise ValueError("gyro_sign must be -1.0 or 1.0.")

        if self.calibration_seconds <= 0:
            raise ValueError("calibration_seconds must be positive.")

        # Initial robot position and heading
        self.x = 0.0
        self.y = 0.0
        self.theta = 90.0 # assuming robot facess +y at initial position, with +x to its right

        # Timing
        self.last_imu_time = None

        # Gyroscope bias calibration
        self.calibration_start_time = None
        self.calibration_samples = []
        self.gyro_bias = 0.0
        self.calibrated = False

        # Grid starts at origin
        self.grid = {(0, 0): 0}

        # ROS subscriptions
        self.imu_sub = self.create_subscription(
            Imu,
            self.imu_topic,
            self.imu_callback,
            10
        )

        self.detection_sub = self.create_subscription(
            Detection2DArray,
            self.detection_topic,
            self.detection_callback,
            10
        )

        self.get_logger().info(
            f"Mapper started. IMU: {self.imu_topic}, "
            f"detections: {self.detection_topic}"
        )

        self.get_logger().info(
            f"Using gyro axis: {self.gyro_axis}, "
            f"sign: {self.gyro_sign:+.0f}"
        )

        self.get_logger().info(
            "Keep the car stationary during gyro calibration."
        )

    def get_gyro_rate(self, msg):
        """Read angular velocity from the selected IMU axis."""
        return float(
            getattr(msg.angular_velocity, self.gyro_axis)
        )

    def imu_callback(self, msg):
        now = time.monotonic()

        # Read the selected angular velocity axis
        angular_rate = self.get_gyro_rate(msg)

        # Start calibration when the first IMU message arrives
        if not self.calibrated:

            if self.calibration_start_time is None:
                self.calibration_start_time = now
                self.get_logger().info(
                    "Starting gyro calibration..."
                )

            elapsed = now - self.calibration_start_time

            if elapsed < self.calibration_seconds:
                self.calibration_samples.append(angular_rate)
                return

            if not self.calibration_samples:
                self.get_logger().warning(
                    "No IMU samples collected during calibration."
                )
                return

            # Calculate average stationary gyro bias
            self.gyro_bias = (
                sum(self.calibration_samples)
                / len(self.calibration_samples)
            )

            self.calibrated = True
            self.last_imu_time = now

            self.get_logger().info(
                f"Gyro calibration complete. "
                f"Axis: {self.gyro_axis}, "
                f"bias: {self.gyro_bias:.5f} rad/s, "
                f"samples: {len(self.calibration_samples)}"
            )

            return

        # Calculate elapsed time
        dt = now - self.last_imu_time
        self.last_imu_time = now

        if dt <= 0 or dt > 1.0:
            return

        # Remove gyro bias and apply axis sign convention
        yaw_rate = self.gyro_sign * (
            angular_rate - self.gyro_bias
        )

        # Integrate heading
        self.theta += yaw_rate * dt

        # Keep heading within [-pi, pi]
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        # Integrate position assuming constant forward speed
        self.x += self.speed * math.cos(self.theta) * dt
        self.y += self.speed * math.sin(self.theta) * dt

        # Record the current cell
        cell = self.get_current_cell()
        self.grid.setdefault(cell, 0)

    def get_current_cell(self):
        """Convert estimated position into grid coordinates."""
        col = math.floor(self.x / self.cell_size)
        row = math.floor(self.y / self.cell_size)

        return (col, row)

    def detection_callback(self, msg):
        if not self.calibrated:
            return

        cell = self.get_current_cell()

        for detection in msg.detections:
            for result in detection.results:

                class_id = str(result.hypothesis.class_id)
                confidence = float(result.hypothesis.score)

                if confidence < self.confidence_threshold:
                    continue

                grid_value = CLASS_ID_TO_GRID.get(class_id)

                if grid_value is None:
                    self.get_logger().warning(
                        f"Unknown YOLO class ID: {class_id}"
                    )
                    continue

                previous_value = self.grid.get(cell, 0)

                # Preserve the higher-priority detection
                if PRIORITY[grid_value] > PRIORITY[previous_value]:
                    self.grid[cell] = grid_value

                self.get_logger().info(
                    f"Detected {class_id}, "
                    f"confidence={confidence:.2f}, "
                    f"cell={cell}, "
                    f"grid value={self.grid[cell]}"
                )

    def save_map(self):
        output_dir = os.path.expanduser("~/walle_output")
        os.makedirs(output_dir, exist_ok=True)

        csv_path = os.path.join(
            output_dir, "field_condition_map.csv"
        )

        json_path = os.path.join(
            output_dir, "field_condition_map.json"
        )

        if not self.grid:
            self.get_logger().warning("Grid is empty.")
            return

        min_col = min(c for c, r in self.grid)
        max_col = max(c for c, r in self.grid)
        min_row = min(r for c, r in self.grid)
        max_row = max(r for c, r in self.grid)

        # Save rectangular CSV grid
        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)

            writer.writerow([
                "row/y",
                *range(min_col, max_col + 1)
            ])

            for row in range(max_row, min_row - 1, -1):
                values = [
                    self.grid.get((col, row), 0)
                    for col in range(min_col, max_col + 1)
                ]

                writer.writerow([row, *values])

        # Save JSON with position and metadata
        output = {
            "cell_size_m": self.cell_size,
            "initial_position": [0.0, 0.0],
            "final_position": [self.x, self.y],
            "final_heading_rad": self.theta,
            "gyro_axis": self.gyro_axis,
            "gyro_sign": self.gyro_sign,
            "gyro_bias": self.gyro_bias,
            "grid": {
                f"{col},{row}": value
                for (col, row), value in self.grid.items()
            },
            "class_values": {
                "0": "no object / unvisited",
                "1": "upright_cone",
                "2": "fallen_cone",
                "3": "golf_ball"
            }
        }

        with open(json_path, "w") as f:
            json.dump(output, f, indent=4)

        self.get_logger().info(f"Saved CSV: {csv_path}")
        self.get_logger().info(f"Saved JSON: {json_path}")

    def destroy_node(self):
        self.save_map()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = FieldGridMapper()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info("Stopping WALLE mapper.")

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()