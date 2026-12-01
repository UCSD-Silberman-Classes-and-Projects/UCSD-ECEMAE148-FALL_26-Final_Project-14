
#!/usr/bin/env python3

import os
import csv
import json
import math
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from vision_msgs.msg import Detection2DArray


CLASS_CODES = {
    'upright_cone': 1,
    'fallen_cone': 2,
    'golf_ball': 3,
}

# Priority when multiple objects appear in one cell
PRIORITY = {0: 0, 1: 1, 3: 2, 2: 3}


class FieldGridMapper(Node):

    def __init__(self):
        super().__init__('field_grid_mapper')

        self.declare_parameter('imu_topic', '/oak/imu/data')
        self.declare_parameter(
            'detection_topic', '/oak/nn/detections'
        )
        self.declare_parameter('speed_mps', 0.5)
        self.declare_parameter('gyro_z_sign', 1.0)
        self.declare_parameter('cell_size', 1.0)
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter(
            'output_dir', os.path.expanduser('~/walle_output')
        )

        self.speed = float(self.get_parameter('speed_mps').value)
        self.gyro_sign = float(
            self.get_parameter('gyro_z_sign').value
        )
        self.cell_size = float(
            self.get_parameter('cell_size').value
        )
        self.threshold = float(
            self.get_parameter('confidence_threshold').value
        )

        self.output_dir = os.path.expanduser(
            self.get_parameter('output_dir').value
        )
        os.makedirs(self.output_dir, exist_ok=True)

        # Position and heading start at the origin
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.last_time = None

        # Estimate gyro bias during initial stationary period
        self.calibration_samples = []
        self.calibration_start = time.monotonic()
        self.gyro_bias = 0.0
        self.calibrated = False

        # Grid indexed by (column, row)
        self.grid = {(0, 0): 0}
        self.last_cell = (0, 0)

        imu_topic = self.get_parameter('imu_topic').value
        detection_topic = self.get_parameter(
            'detection_topic'
        ).value

        self.imu_sub = self.create_subscription(
            Imu, imu_topic, self.imu_callback, 50
        )

        self.detection_sub = self.create_subscription(
            Detection2DArray,
            detection_topic,
            self.detection_callback,
            10
        )

        self.get_logger().info('WALLE mapper initialized')
        self.get_logger().info('Starting position: (0, 0)')
        self.get_logger().info(
            'Keep the car stationary for 2 seconds!'
        )

    def current_cell(self):
        col = math.floor(self.x / self.cell_size)
        row = math.floor(self.y / self.cell_size)
        return col, row

    def imu_callback(self, msg):

        now = time.monotonic()

        # Collect stationary gyro samples to estimate bias
        if not self.calibrated:

            self.calibration_samples.append(
                msg.angular_velocity.z
            )

            if now - self.calibration_start >= 2.0:

                self.gyro_bias = sum(
                    self.calibration_samples
                ) / len(self.calibration_samples)

                self.calibrated = True
                self.last_time = now

                self.get_logger().info(
                    f'Gyro calibrated. Bias: {self.gyro_bias:.5f}'
                )

            return

        dt = now - self.last_time
        self.last_time = now

        if dt <= 0 or dt > 0.2:
            return

        old_x, old_y = self.x, self.y

        # Correct gyro bias and integrate heading
        omega = (
            msg.angular_velocity.z - self.gyro_bias
        ) * self.gyro_sign

        self.theta += omega * dt

        # Integrate constant forward velocity
        self.x += self.speed * math.cos(self.theta) * dt
        self.y += self.speed * math.sin(self.theta) * dt

        # Mark cells crossed between updates
        distance = math.hypot(
            self.x - old_x, self.y - old_y
        )

        steps = max(1, math.ceil(distance / 0.05))

        for i in range(steps + 1):

            f = i / steps
            px = old_x + f * (self.x - old_x)
            py = old_y + f * (self.y - old_y)

            cell = (
                math.floor(px / self.cell_size),
                math.floor(py / self.cell_size)
            )

            self.grid.setdefault(cell, 0)

        # Log cell transitions
        cell = self.current_cell()

        if cell != self.last_cell:
            self.get_logger().info(
                f'Entered cell {cell} | '
                f'Position: ({self.x:.2f}, {self.y:.2f})'
            )
            self.last_cell = cell

    def detection_callback(self, msg):

        if not self.calibrated:
            return

        cell = self.current_cell()

        current_code = self.grid.get(cell, 0)

        for detection in msg.detections:

            if not detection.results:
                continue

            result = detection.results[0]

            label = result.hypothesis.class_id.lower().strip()
            confidence = result.hypothesis.score

            if confidence < self.threshold:
                continue

            code = CLASS_CODES.get(label, 0)

            if code == 0:
                continue

            if PRIORITY[code] > PRIORITY[current_code]:

                current_code = code
                self.grid[cell] = code

            self.get_logger().info(
                f'{label}: cell={cell}, '
                f'code={code}, confidence={confidence:.2f}'
            )

    def save_results(self):

        csv_path = os.path.join(
            self.output_dir, 'field_condition_map.csv'
        )

        with open(csv_path, 'w', newline='') as f:

            writer = csv.writer(f)
            writer.writerow([
                'column', 'row', 'condition'
            ])

            for (col, row), code in sorted(self.grid.items()):
                writer.writerow([col, row, code])

        cols = [c for c, r in self.grid]
        rows = [r for c, r in self.grid]

        matrix = []

        for row in range(max(rows), min(rows) - 1, -1):

            matrix.append([
                self.grid.get((col, row), 0)
                for col in range(min(cols), max(cols) + 1)
            ])

        data = {
            'cell_size_m': self.cell_size,
            'final_position': {
                'x': self.x,
                'y': self.y,
                'heading_rad': self.theta
            },
            'grid': matrix,
            'cells': {
                f'{c},{r}': value
                for (c, r), value in self.grid.items()
            }
        }

        json_path = os.path.join(
            self.output_dir, 'field_condition_map.json'
        )

        with open(json_path, 'w') as f:
            json.dump(data, f, indent=4)

        self.get_logger().info(
            f'Saved map to {self.output_dir}'
        )

    def destroy_node(self):
        self.save_results()
        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)
    node = FieldGridMapper()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
