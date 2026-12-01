
#!/usr/bin/env python3

import os
import csv
import json
import math
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray


# YOLO classes and their map values
CLASS_CODES = {
    'upright_cone': 1,
    'fallen_cone': 2,
    'golf_ball': 3,
}

# If multiple objects are detected in one cell,
# fallen cone takes priority, followed by golf ball.
PRIORITY = {
    0: 0,
    1: 1,
    3: 2,
    2: 3,
}


class FieldGridMapper(Node):

    def __init__(self):
        super().__init__('field_grid_mapper')

        # ---------------- PARAMETERS ----------------

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter(
            'detection_topic', '/oak/nn/detections'
        )
        self.declare_parameter('cell_size', 1.0)
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter(
            'output_dir',
            os.path.expanduser('~/walle_output')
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

        odom_topic = self.get_parameter(
            'odom_topic'
        ).value

        detection_topic = self.get_parameter(
            'detection_topic'
        ).value

        # ---------------- POSITION ----------------

        # Initial position and heading
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.last_time = None
        self.last_v = 0.0
        self.last_w = 0.0

        # Grid:
        # key = (column, row)
        # value = cell information
        self.grid = {}

        self.create_cell(0, 0)

        # ---------------- SUBSCRIBERS ----------------

        self.odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self.odom_callback,
            20
        )

        self.detection_sub = self.create_subscription(
            Detection2DArray,
            detection_topic,
            self.detection_callback,
            10
        )

        self.get_logger().info(
            'WALLE Field Grid Mapper started'
        )

        self.get_logger().info(
            f'Odometry topic: {odom_topic}'
        )

        self.get_logger().info(
            f'Detection topic: {detection_topic}'
        )

        self.get_logger().info(
            'Initial position: (0, 0)'
        )

    # ------------------------------------------------
    # GRID MANAGEMENT
    # ------------------------------------------------

    def get_cell(self):

        col = math.floor(self.x / self.cell_size)
        row = math.floor(self.y / self.cell_size)

        return col, row

    def create_cell(self, col, row):

        key = (col, row)

        if key not in self.grid:

            self.grid[key] = {
                'condition': 0,
                'object': 'none',
                'confidence': 0.0,
                'visits': 0
            }

        return self.grid[key]

    def mark_visited_cells(self, old_x, old_y):

        # Sample the path between odometry updates
        # so we don't skip cells at higher speeds.

        distance = math.hypot(
            self.x - old_x,
            self.y - old_y
        )

        steps = max(
            1,
            math.ceil(distance / (self.cell_size * 0.1))
        )

        for i in range(steps + 1):

            fraction = i / steps

            px = old_x + fraction * (self.x - old_x)
            py = old_y + fraction * (self.y - old_y)

            col = math.floor(px / self.cell_size)
            row = math.floor(py / self.cell_size)

            cell = self.create_cell(col, row)
            self.last_visited_cell = (0, 0)

            if (col, row) != self.last_visited_cell:
                cell['visits'] += 1
                self.last_visited_cell = (col, row)

    # ------------------------------------------------
    # ODOMETRY CALLBACK
    # ------------------------------------------------

    def odom_callback(self, msg):

        now = time.monotonic()

        # Get measured velocities
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        if self.last_time is None:

            self.last_time = now
            self.last_v = v
            self.last_w = w

            return

        dt = now - self.last_time

        self.last_time = now

        # Ignore unusually large time gaps
        if dt <= 0.0 or dt > 0.5:

            self.last_v = v
            self.last_w = w

            return

        old_x = self.x
        old_y = self.y

        # Average consecutive velocity measurements
        v_avg = 0.5 * (v + self.last_v)
        w_avg = 0.5 * (w + self.last_w)

        # Integrate heading
        theta_mid = self.theta + 0.5 * w_avg * dt

        # Integrate position
        self.x += v_avg * math.cos(theta_mid) * dt
        self.y += v_avg * math.sin(theta_mid) * dt

        self.theta += w_avg * dt

        # Keep heading within [-pi, pi]
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        self.last_v = v
        self.last_w = w

        # Mark cells traversed
        self.mark_visited_cells(old_x, old_y)

    # ------------------------------------------------
    # YOLO DETECTION CALLBACK
    # ------------------------------------------------

    def detection_callback(self, msg):

        col, row = self.get_cell()

        cell = self.create_cell(col, row)

        for detection in msg.detections:

            if not detection.results:
                continue

            result = detection.results[0]

            label = (
                result.hypothesis.class_id
                .lower()
                .strip()
            )

            confidence = result.hypothesis.score

            if confidence < self.threshold:
                continue

            # Convert class into map value
            code = CLASS_CODES.get(label, 0)

            if code == 0:
                continue

            # Update only if this detection has higher priority
            old_code = cell['condition']

            if PRIORITY[code] > PRIORITY[old_code]:

                cell['condition'] = code
                cell['object'] = label
                cell['confidence'] = float(confidence)

            self.get_logger().info(
                f'Detected {label} '
                f'| Code: {code} '
                f'| Cell: ({col}, {row}) '
                f'| Position: ({self.x:.2f}, {self.y:.2f})'
            )

    # ------------------------------------------------
    # SAVE RESULTS
    # ------------------------------------------------

    def save_results(self):

        # Save individual cell records
        csv_path = os.path.join(
            self.output_dir,
            'field_condition_map.csv'
        )

        with open(csv_path, 'w', newline='') as f:

            writer = csv.writer(f)

            writer.writerow([
                'column',
                'row',
                'condition',
                'object',
                'confidence',
                'visits'
            ])

            for (col, row), cell in sorted(
                self.grid.items(),
                key=lambda item: (item[0][1], item[0][0])
            ):

                writer.writerow([
                    col,
                    row,
                    cell['condition'],
                    cell['object'],
                    cell['confidence'],
                    cell['visits']
                ])

        # Save a readable 2D matrix
        cols = [c for c, r in self.grid]
        rows = [r for c, r in self.grid]

        min_col, max_col = min(cols), max(cols)
        min_row, max_row = min(rows), max(rows)

        matrix = []

        for row in range(max_row, min_row - 1, -1):

            matrix_row = []

            for col in range(min_col, max_col + 1):

                cell = self.grid.get((col, row))

                matrix_row.append(
                    cell['condition'] if cell else 0
                )

            matrix.append(matrix_row)

        # Save JSON with position and map information
        json_path = os.path.join(
            self.output_dir,
            'field_condition_map.json'
        )

        output = {
            'cell_size_m': self.cell_size,
            'final_position': {
                'x': self.x,
                'y': self.y,
                'heading': self.theta
            },
            'grid': matrix,
            'cells': {
                f'{col},{row}': cell
                for (col, row), cell in self.grid.items()
            }
        }

        with open(json_path, 'w') as f:
            json.dump(output, f, indent=4)

        self.get_logger().info(
            f'CSV saved: {csv_path}'
        )

        self.get_logger().info(
            f'JSON saved: {json_path}'
        )

        self.get_logger().info(
            f'Final position: ({self.x:.2f}, {self.y:.2f})'
        )

        self.get_logger().info(
            f'Total visited cells: {len(self.grid)}'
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
