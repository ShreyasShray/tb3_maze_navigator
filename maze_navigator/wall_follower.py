import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscriber = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

    def scan_callback(self, msg):
        ranges = msg.ranges
        front = min(min(ranges[0:15]), min(ranges[345:360]))
        left  = min(ranges[80:100])
        right = min(ranges[260:280])

        twist = Twist()

        if front < 0.5:
            # Wall ahead — turn left
            twist.linear.x = 0.0
            twist.angular.z = 0.5
        elif right > 0.8:
            # Lost right wall — turn right
            twist.linear.x = 0.15
            twist.angular.z = -0.4
        elif right < 0.4:
            # Too close to right wall — turn left
            twist.linear.x = 0.15
            twist.angular.z = 0.3
        else:
            # Follow wall
            twist.linear.x = 0.2
            twist.angular.z = 0.0

        self.publisher.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()