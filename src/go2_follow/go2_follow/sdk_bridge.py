"""GO2 SDK bridge: sport via ROS API (default) or unitree_sdk2py DDS (optional)."""

from __future__ import annotations

import json
import os
import sys
import threading
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go2_follow.ros_sport_backend import RosSdkClients
from go2_follow.sdk_actions import execute_action, list_all_actions


def _resolve_sdk_root() -> str:
    env_path = os.environ.get('UNITREE_SDK2_PYTHON_PATH', '').strip()
    if env_path and os.path.isdir(env_path):
        return env_path
    here = os.path.abspath(os.path.dirname(__file__))
    for rel in ('../../../third_party/unitree_sdk2_python', '../../../../third_party/unitree_sdk2_python'):
        norm = os.path.normpath(os.path.join(here, rel))
        if os.path.isdir(os.path.join(norm, 'unitree_sdk2py')):
            return norm
    return ''


_SDK_ROOT = _resolve_sdk_root()
if _SDK_ROOT and _SDK_ROOT not in sys.path:
    sys.path.insert(0, _SDK_ROOT)


class SdkClients:
    def __init__(self, timeout: float):
        from unitree_sdk2py.go2.sport.sport_client import SportClient
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
        from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient
        from unitree_sdk2py.go2.robot_state.robot_state_client import RobotStateClient
        from unitree_sdk2py.go2.vui.vui_client import VuiClient
        from unitree_sdk2py.go2.video.video_client import VideoClient

        self.sport = SportClient()
        self.sport.SetTimeout(timeout)
        self.sport.Init()
        self.motion_switcher: Optional[Any] = None
        self.obstacles_avoid: Optional[Any] = None
        self.robot_state: Optional[Any] = None
        self.vui: Optional[Any] = None
        self.video: Optional[Any] = None
        self._optional_map = {
            'motion_switcher': (MotionSwitcherClient, 'motion_switcher'),
            'obstacles_avoid': (ObstaclesAvoidClient, 'obstacles_avoid'),
            'robot_state': (RobotStateClient, 'robot_state'),
            'vui': (VuiClient, 'vui'),
            'video': (VideoClient, 'video'),
        }

    def init_optional(self, name: str, enabled: bool) -> None:
        if not enabled or name not in self._optional_map:
            return
        cls, attr = self._optional_map[name]
        client = cls()
        client.SetTimeout(5.0)
        client.Init()
        setattr(self, attr, client)


class SdkBridgeNode(Node):
    def __init__(self):
        super().__init__('go2_sdk_bridge')

        self.declare_parameter('sport_transport', 'ros')
        self.declare_parameter('dds_domain', 0)
        self.declare_parameter('network_interface', '')
        self.declare_parameter('sdk_timeout', 10.0)
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('sport_request_topic', '/api/sport/request')
        self.declare_parameter('cmd_vel_timeout', 0.25)
        self.declare_parameter('allow_reverse', True)
        self.declare_parameter('allow_lateral', True)
        self.declare_parameter('min_linear_speed', 0.15)
        self.declare_parameter('min_lateral_speed', 0.15)
        self.declare_parameter('min_angular_speed', 0.15)
        self.declare_parameter('zero_epsilon', 0.02)
        self.declare_parameter('enable_motion_switcher', False)
        self.declare_parameter('enable_obstacles_avoid', False)
        self.declare_parameter('enable_robot_state', False)
        self.declare_parameter('enable_vui', False)
        self.declare_parameter('enable_video', False)
        self.declare_parameter('auto_release_motion_mode', False)

        transport = str(self.get_parameter('sport_transport').value).lower()
        self._transport = transport

        if transport == 'ros':
            self._clients = RosSdkClients(self)
            self.get_logger().info('Sport transport: ROS /api/sport/request (onboard safe)')
        elif transport == 'sdk':
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            domain = int(self.get_parameter('dds_domain').value)
            iface = str(self.get_parameter('network_interface').value).strip()
            if iface:
                ChannelFactoryInitialize(domain, iface)
            else:
                ChannelFactoryInitialize(domain)
            timeout = float(self.get_parameter('sdk_timeout').value)
            self._clients = SdkClients(timeout)
            self._clients.init_optional('motion_switcher', bool(self.get_parameter('enable_motion_switcher').value))
            self._clients.init_optional('obstacles_avoid', bool(self.get_parameter('enable_obstacles_avoid').value))
            self._clients.init_optional('robot_state', bool(self.get_parameter('enable_robot_state').value))
            self._clients.init_optional('vui', bool(self.get_parameter('enable_vui').value))
            self._clients.init_optional('video', bool(self.get_parameter('enable_video').value))
            if bool(self.get_parameter('auto_release_motion_mode').value):
                self._release_motion_mode()
            self.get_logger().info('Sport transport: unitree_sdk2py DDS')
        else:
            raise ValueError(f'Unknown sport_transport: {transport}')

        self._rate = float(self.get_parameter('rate').value)
        self._cmd_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self._allow_reverse = bool(self.get_parameter('allow_reverse').value)
        self._allow_lateral = bool(self.get_parameter('allow_lateral').value)
        self._min_linear = float(self.get_parameter('min_linear_speed').value)
        self._min_lateral = float(self.get_parameter('min_lateral_speed').value)
        self._min_angular = float(self.get_parameter('min_angular_speed').value)
        self._zero_eps = float(self.get_parameter('zero_epsilon').value)
        self._cmd_counter = self._cmd_timeout
        self._last_move = (0.0, 0.0, 0.0)
        self._is_moving = False
        self._lock = threading.Lock()

        cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.create_subscription(Twist, cmd_topic, self._cmd_vel_cb, 10)
        self.create_subscription(String, '/go2_follow/action_cmd', self._action_cmd_cb, 10)
        self.create_service(Trigger, '/go2_follow/list_actions', self._list_actions_srv)
        self.create_timer(1.0 / self._rate, self._timer_cb)

        self.get_logger().info(
            f'GO2 bridge ready [{transport}]. reverse={self._allow_reverse}, '
            f'lateral={self._allow_lateral}. Actions: {len(list_all_actions())}+'
        )

    def _release_motion_mode(self) -> None:
        msc = self._clients.motion_switcher
        if msc is None:
            return
        try:
            code, result = msc.CheckMode()
            if code == 0 and result and result.get('name'):
                self.get_logger().info(f'Releasing motion mode: {result.get("name")}')
                msc.ReleaseMode()
        except Exception as exc:
            self.get_logger().warn(f'Motion mode release skipped: {exc}')

    def _snap_min(self, value: float, minimum: float) -> float:
        if abs(value) <= self._zero_eps:
            return 0.0
        if abs(value) < minimum:
            return minimum if value > 0.0 else -minimum
        return value

    def _limit_twist(self, msg: Twist) -> tuple:
        vx = float(msg.linear.x)
        vy = float(msg.linear.y) if self._allow_lateral else 0.0
        wz = float(msg.angular.z)

        if vx < 0.0 and not self._allow_reverse:
            vx = 0.0
        elif vx > 0.0:
            vx = self._snap_min(vx, self._min_linear)
        elif vx < 0.0:
            vx = self._snap_min(vx, self._min_linear)

        if self._allow_lateral:
            vy = self._snap_min(vy, self._min_lateral)
        if abs(wz) > self._zero_eps:
            wz = self._snap_min(wz, self._min_angular)
        return vx, vy, wz

    def _publish_move(self, vx: float, vy: float, wz: float) -> None:
        moving = (
            abs(vx) > self._zero_eps
            or abs(vy) > self._zero_eps
            or abs(wz) > self._zero_eps
        )
        try:
            if moving:
                self._clients.sport.Move(vx, vy, wz)
                self._is_moving = True
            elif self._is_moving:
                self._clients.sport.StopMove()
                self._is_moving = False
        except Exception as exc:
            self.get_logger().error(f'Sport move failed: {exc}')

    def _cmd_vel_cb(self, msg: Twist) -> None:
        vx, vy, wz = self._limit_twist(msg)
        with self._lock:
            self._last_move = (vx, vy, wz)
            self._publish_move(vx, vy, wz)
            self._cmd_counter = 0.0

    def _timer_cb(self) -> None:
        with self._lock:
            if self._cmd_counter >= self._cmd_timeout:
                if self._is_moving:
                    try:
                        self._clients.sport.StopMove()
                    except Exception:
                        pass
                    self._is_moving = False
            else:
                self._cmd_counter += 1.0 / self._rate
                if self._is_moving:
                    vx, vy, wz = self._last_move
                    self._publish_move(vx, vy, wz)

    def _action_cmd_cb(self, msg: String) -> None:
        raw = msg.data.strip()
        params = {}
        action = raw
        if raw.startswith('{'):
            try:
                payload = json.loads(raw)
                action = str(payload.get('action', ''))
                params = payload.get('params', {}) or {}
            except json.JSONDecodeError:
                self.get_logger().error(f'Invalid action JSON: {raw}')
                return
        ok, detail = execute_action(self._clients, action, params)
        log_fn = self.get_logger().info if ok else self.get_logger().warn
        log_fn(f'action_cmd {action}: {detail}')

    def _list_actions_srv(self, _request, response):
        response.success = True
        response.message = ','.join(list_all_actions())
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SdkBridgeNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()