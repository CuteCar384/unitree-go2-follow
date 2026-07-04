"""GO2 follow node: subscribe /scan, publish /cmd_vel (jie_deamon-style)."""

from __future__ import annotations

import json

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from go2_follow.lidar_tracker import FOLLOW_DIST, RECTANGLE_WIDTH, FollowState, LidarTracker


class FollowNode(Node):
    def __init__(self):
        super().__init__('go2_follow')

        self.declare_parameter('active', True)
        self.declare_parameter('moving_enabled', False)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('target_x', FOLLOW_DIST)
        self.declare_parameter('target_y', 0.0)

        self._state = FollowState(
            active=bool(self.get_parameter('active').value),
            moving_enabled=bool(self.get_parameter('moving_enabled').value),
            target_x=float(self.get_parameter('target_x').value),
            target_y=float(self.get_parameter('target_y').value),
        )
        self._tracker = LidarTracker(self._state)

        scan_topic = self.get_parameter('scan_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value

        self._cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self._telemetry_pub = self.create_publisher(String, '/follow/telemetry', 10)
        self._last_cmd = Twist()
        self.create_subscription(LaserScan, scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, '/follow/active', self._active_cb, 10)
        self.create_subscription(Bool, '/follow/enable_move', self._move_cb, 10)
        self.create_subscription(Point, '/follow/target', self._target_cb, 10)

        self.create_service(SetBool, '/follow/set_active', self._set_active_srv)
        self.create_service(SetBool, '/follow/set_move', self._set_move_srv)
        self.create_service(Trigger, '/follow/start', self._start_srv)
        self.create_service(Trigger, '/follow/stop', self._stop_srv)

        self.get_logger().info(
            'GO2 follow ready. '
            'Services: /follow/start, /follow/stop, /follow/set_active, /follow/set_move. '
            'Topics: /follow/target (geometry_msgs/Point), /follow/active, /follow/enable_move'
        )

    def _scan_cb(self, msg: LaserScan) -> None:
        cmd = self._tracker.process_scan(msg)
        if self._state.active and self._state.moving_enabled:
            self._cmd_pub.publish(cmd)
            self._last_cmd = cmd
        self._publish_telemetry()

    def _publish_telemetry(self) -> None:
        points = self._state.cached_points
        max_points = 180
        step = max(1, len(points) // max_points) if points else 1
        sampled = [
            {'x': round(px, 3), 'y': round(py, 3)}
            for i, (px, py) in enumerate(points)
            if i % step == 0
        ]
        payload = {
            'type': 'scan_data',
            'target': {
                'x': round(self._state.target_x, 3),
                'y': round(self._state.target_y, 3),
            },
            'is_moving_enabled': self._state.moving_enabled,
            'is_active': self._state.active,
            'mode': 1,
            'velocity': {
                'vx': round(self._last_cmd.linear.x, 3),
                'vy': round(self._last_cmd.linear.y, 3),
                'wz': round(self._last_cmd.angular.z, 3),
            },
            'rectangle_width': RECTANGLE_WIDTH,
            'points': sampled,
        }
        self._telemetry_pub.publish(String(data=json.dumps(payload)))

    def _active_cb(self, msg: Bool) -> None:
        self._state.active = msg.data
        self.get_logger().info(f'follow active={msg.data}')

    def _move_cb(self, msg: Bool) -> None:
        self._state.moving_enabled = msg.data
        self.get_logger().info(f'follow moving_enabled={msg.data}')

    def _target_cb(self, msg: Point) -> None:
        self._state.target_x = msg.x
        self._state.target_y = msg.y
        self.get_logger().info(f'follow target=({msg.x:.2f}, {msg.y:.2f})')

    def _set_active_srv(self, request: SetBool.Request, response: SetBool.Response):
        self._state.active = request.data
        response.success = True
        response.message = f'active={request.data}'
        return response

    def _set_move_srv(self, request: SetBool.Request, response: SetBool.Response):
        self._state.moving_enabled = request.data
        response.success = True
        response.message = f'moving_enabled={request.data}'
        return response

    def _start_srv(self, _request: Trigger.Request, response: Trigger.Response):
        self._state.active = True
        self._state.moving_enabled = True
        response.success = True
        response.message = 'follow started'
        self.get_logger().info(response.message)
        return response

    def _stop_srv(self, _request: Trigger.Request, response: Trigger.Response):
        self._state.moving_enabled = False
        self._cmd_pub.publish(Twist())
        response.success = True
        response.message = 'follow stopped'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FollowNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()