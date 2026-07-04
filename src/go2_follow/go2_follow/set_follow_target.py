"""CLI helper: set follow target from command line."""

import sys

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool


class SetFollowTarget(Node):
    def __init__(self, x: float, y: float, start: bool):
        super().__init__('set_follow_target')
        pub = self.create_publisher(Point, '/follow/target', 10)
        active_pub = self.create_publisher(Bool, '/follow/enable_move', 10)

        msg = Point(x=x, y=y, z=0.0)
        pub.publish(msg)
        self.get_logger().info(f'Published /follow/target ({x:.2f}, {y:.2f})')

        if start:
            active_pub.publish(Bool(data=True))
            self.get_logger().info('Published /follow/enable_move true')


def main(args=None):
    argv = sys.argv[1:]
    x = float(argv[0]) if len(argv) > 0 else 0.4
    y = float(argv[1]) if len(argv) > 1 else 0.0
    start = '--start' in argv or '-s' in argv

    rclpy.init(args=args)
    node = SetFollowTarget(x, y, start)
    rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()