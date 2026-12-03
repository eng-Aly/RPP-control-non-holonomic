#!/usr/bin/env python3

import math
import argparse

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class PathPublisher(Node):

    def __init__(self, mode):

        super().__init__("path_publisher")

        self.path_pub = self.create_publisher(
            Path,
            "/path",
            10
        )

        self.mode = mode

        if mode == "simple":
            self.points = self.generate_simple()

        elif mode == "curve":
            self.points = self.generate_curve()

        elif mode == "circle":
            self.points = self.generate_circle()

        elif mode == "s_curve":
            self.points = self.generate_s_curve()

        elif mode == "l_shape":
            self.points = self.generate_l_shape()

        elif mode == "u_turn":
            self.points = self.generate_u_turn()

        elif mode == "figure8":
            self.points = self.generate_figure8()

        else:
            raise RuntimeError(f"Unknown mode: {mode}")

        self.get_logger().info(
            f"Generated {len(self.points)} path points for mode '{mode}'"
        )

        self.timer = self.create_timer(
            0.5,
            self.publish_path
        )

    # ============================================================
    # Path Generators
    # ============================================================

    def generate_simple(self):

        return [
            (0.0, 0.0),
            (.5, 0.0),
            (1.0, 0.0),
            (1.3, 0.0),
            (1.5, 0.0),
            (1.8, 0.0),
            (2.0, 0.0),
            (2.3, 0.0),
            (2.5, 0.0),
            (2.67, 0.0),
            (3.0, 0.0),
        ]

    def generate_curve(self):

        points = []

        for i in range(100):
            x = i * 0.05
            y = -0.1 * x * x

            points.append((x, y))

        return points

    def generate_circle(self, radius=5.0, num_points=120):

        points = []

        for i in range(num_points + 1):

            theta = 2.0 * math.pi * i / num_points

            x = radius * math.cos(theta)
            y = radius * math.sin(theta)

            points.append((x, y))

        return points

    def generate_s_curve(self):

        points = []

        for i in range(200):

            x = i * 0.1
            y = 2.0 * math.sin(x / 3.0)

            points.append((x, y))

        return points

    def generate_l_shape(self):

        points = []

        for x in range(0, 11):
            points.append((float(x), 0.0))

        for y in range(1, 11):
            points.append((10.0, float(y)))

        return points

    def generate_u_turn(self):

        points = []

        for i in range(50):
            points.append((i * 0.1, 0.0))

        radius = 2.0

        for i in range(60):

            theta = -math.pi / 2.0 + i * math.pi / 59.0

            x = 5.0 + radius * math.cos(theta)
            y = 2.0 + radius * math.sin(theta)

            points.append((x, y))

        for i in range(50):

            x = 5.0 - i * 0.1
            y = 4.0

            points.append((x, y))

        return points

    def generate_figure8(self):

        points = []

        for i in range(250):

            t = 2.0 * math.pi * i / 249.0

            x = 4.0 * math.sin(t)
            y = 4.0 * math.sin(t) * math.cos(t)

            points.append((x, y))

        return points

    # ============================================================
    # Publish
    # ============================================================

    def publish_path(self):

        now = self.get_clock().now().to_msg()

        path = Path()

        path.header.stamp = now
        path.header.frame_id = "odom"

        for x, y in self.points:

            pose = PoseStamped()

            pose.header.stamp = now
            pose.header.frame_id = "odom"

            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0

            pose.pose.orientation.w = 1.0

            path.poses.append(pose)

        self.path_pub.publish(path)

    # ============================================================


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        default="simple",
        choices=[
            "simple",
            "curve",
            "circle",
            "s_curve",
            "l_shape",
            "u_turn",
            "figure8",
        ]
    )

    args = parser.parse_args()

    rclpy.init()

    node = PathPublisher(args.mode)

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
