#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class SectorScanNode(Node):
    def __init__(self):
        super().__init__('sector_scan_node')
        self.sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        # half-width of each sector, in degrees
        self.sector_half_deg = 10.0

    def angle_to_index(self, angle_rad, msg):
        idx = int(round((angle_rad - msg.angle_min) / msg.angle_increment))
        return idx % len(msg.ranges)

    def sector_min(self, center_deg, msg):
        center_rad = math.radians(center_deg % 360)
        half_rad = math.radians(self.sector_half_deg)
        n = len(msg.ranges)
        step = max(1, int(half_rad / msg.angle_increment))
        center_idx = self.angle_to_index(center_rad, msg)

        vals = []
        for offset in range(-step, step + 1):
            idx = (center_idx + offset) % n
            r = msg.ranges[idx]
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                vals.append(r)

        return min(vals) if vals else float('inf')

    def scan_callback(self, msg):
        front = self.sector_min(0, msg)     # 0 deg
        left = self.sector_min(90, msg)     # 90 deg (CCW from front)
        right = self.sector_min(270, msg)   # -90 deg / 270 deg

        self.get_logger().info(
            f'Front: {front:.2f} m | Left: {left:.2f} m | Right: {right:.2f} m')


def main(args=None):
    rclpy.init(args=args)
    node = SectorScanNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
