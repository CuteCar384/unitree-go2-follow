"""HTTP + WebSocket server compatible with jie_deamon web UI."""

from __future__ import annotations

import base64
import hashlib
import json
import os
import socket
import struct
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, Optional, Set
from urllib.parse import urlparse

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from go2_follow.lidar_tracker import RECTANGLE_WIDTH


HTTP_PORT = 8080
WS_PORT = 8890


def _local_ip() -> str:
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect(('8.8.8.8', 80))
        ip = sock.getsockname()[0]
        sock.close()
        return ip
    except OSError:
        return '127.0.0.1'


def _ws_accept_key(key: str) -> str:
    magic = (key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode('utf-8')
    digest = hashlib.sha1(magic).digest()
    return base64.b64encode(digest).decode('ascii')


def _recv_ws_frame(sock: socket.socket) -> Optional[str]:
    header = sock.recv(2)
    if len(header) < 2:
        return None
    opcode = header[0] & 0x0F
    if opcode == 0x08:
        return None
    masked = header[1] & 0x80
    length = header[1] & 0x7F
    if length == 126:
        length = struct.unpack('!H', sock.recv(2))[0]
    elif length == 127:
        length = struct.unpack('!Q', sock.recv(8))[0]
    mask = sock.recv(4) if masked else b''
    payload = b''
    while len(payload) < length:
        chunk = sock.recv(length - len(payload))
        if not chunk:
            return None
        payload += chunk
    if masked:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return payload.decode('utf-8', errors='replace')


def _send_ws_text(sock: socket.socket, text: str) -> None:
    data = text.encode('utf-8')
    frame = bytearray([0x81])
    length = len(data)
    if length < 126:
        frame.append(length)
    elif length < 65536:
        frame.append(126)
        frame.extend(struct.pack('!H', length))
    else:
        frame.append(127)
        frame.extend(struct.pack('!Q', length))
    frame.extend(data)
    sock.sendall(frame)


class _WebApiHandler(SimpleHTTPRequestHandler):
    web_root = '.'
    status_provider: Callable[[], Dict] = lambda: {}
    set_target_cb: Callable[[float, float], None] = lambda _x, _y: None
    set_moving_cb: Callable[[bool], None] = lambda _v: None
    set_active_cb: Callable[[bool], None] = lambda _v: None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=self.web_root, **kwargs)

    def log_message(self, format, *args):
        return

    def _send_json(self, payload: Dict, code: int = 200) -> None:
        body = json.dumps(payload).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.end_headers()

    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/api/status':
            self._send_json(self.status_provider())
            return
        super().do_GET()

    def do_POST(self):
        path = urlparse(self.path).path
        length = int(self.headers.get('Content-Length', '0') or 0)
        body = self.rfile.read(length).decode('utf-8') if length else ''
        data = {}
        if body:
            try:
                data = json.loads(body)
            except json.JSONDecodeError:
                data = {}

        if path == '/api/set_target':
            self.set_target_cb(float(data.get('x', 0.0)), float(data.get('y', 0.0)))
            self._send_json({'ok': True})
            return
        if path == '/api/set_moving':
            enabled = bool(data.get('enabled', 'true' in body))
            self.set_moving_cb(enabled)
            self._send_json({'ok': True})
            return
        if path == '/api/set_active':
            active = bool(data.get('active', 'true' in body))
            self.set_active_cb(active)
            self._send_json({'ok': True})
            return
        self.send_error(404)


class WebServerNode(Node):
    def __init__(self):
        super().__init__('go2_follow_web')

        self.declare_parameter('enable_web', True)
        self.declare_parameter('bind_host', '0.0.0.0')
        self.declare_parameter('http_port', HTTP_PORT)
        self.declare_parameter('ws_port', WS_PORT)
        self.declare_parameter('web_root', '')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        if not bool(self.get_parameter('enable_web').value):
            self.get_logger().info('Web server disabled')
            self._enabled = False
            return

        self._enabled = True
        self._bind_host = str(self.get_parameter('bind_host').value)
        self._http_port = int(self.get_parameter('http_port').value)
        self._ws_port = int(self.get_parameter('ws_port').value)
        self._control_mode = 1
        self._last_cmd = Twist()
        self._telemetry: Dict = {}

        web_root = self.get_parameter('web_root').value
        if not web_root:
            from ament_index_python.packages import get_package_share_directory
            web_root = os.path.join(get_package_share_directory('go2_follow'), 'web')
        self._web_root = web_root

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self._target_pub = self.create_publisher(Point, '/follow/target', 10)
        self._active_pub = self.create_publisher(Bool, '/follow/active', 10)
        self._move_pub = self.create_publisher(Bool, '/follow/enable_move', 10)
        self._cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self._action_pub = self.create_publisher(String, '/go2_follow/action_cmd', 10)

        self.create_subscription(String, '/follow/telemetry', self._telemetry_cb, 10)

        self._ws_clients: Set[socket.socket] = set()
        self._ws_lock = threading.Lock()
        self._running = True

        _WebApiHandler.web_root = self._web_root
        _WebApiHandler.status_provider = self._status_dict
        _WebApiHandler.set_target_cb = self._set_target
        _WebApiHandler.set_moving_cb = self._set_moving
        _WebApiHandler.set_active_cb = self._set_active

        self._http_thread = threading.Thread(target=self._run_http, daemon=True)
        self._ws_thread = threading.Thread(target=self._run_ws, daemon=True)
        self._http_thread.start()
        self._ws_thread.start()

        ip = _local_ip()
        self.get_logger().info(
            f'HTTP listening on {self._bind_host}:{self._http_port} (LAN: http://{ip}:{self._http_port})'
        )
        self.get_logger().info(
            f'WebSocket listening on {self._bind_host}:{self._ws_port} (LAN: ws://{ip}:{self._ws_port})'
        )

    def destroy_node(self):
        self._running = False
        with self._ws_lock:
            for client in list(self._ws_clients):
                try:
                    client.close()
                except OSError:
                    pass
            self._ws_clients.clear()
        super().destroy_node()

    def _status_dict(self) -> Dict:
        telem = self._telemetry or {}
        target = telem.get('target', {'x': 0.4, 'y': 0.0})
        return {
            'is_moving_enabled': telem.get('is_moving_enabled', False),
            'is_active': telem.get('is_active', True),
            'target': target,
        }

    def _telemetry_cb(self, msg: String) -> None:
        try:
            self._telemetry = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self._broadcast(self._telemetry)

    def _set_target(self, x: float, y: float) -> None:
        self._target_pub.publish(Point(x=x, y=y, z=0.0))
        self.get_logger().info(f'Web set target ({x:.2f}, {y:.2f})')

    def _set_moving(self, enabled: bool) -> None:
        self._move_pub.publish(Bool(data=enabled))
        self.get_logger().info(f'Web moving_enabled={enabled}')

    def _set_active(self, active: bool) -> None:
        self._active_pub.publish(Bool(data=active))
        self.get_logger().info(f'Web active={active}')

    def _handle_ws_message(self, text: str) -> None:
        try:
            msg = json.loads(text)
        except json.JSONDecodeError:
            return

        msg_type = msg.get('type', '')
        if msg_type == 'set_target':
            self._set_target(float(msg.get('x', 0.0)), float(msg.get('y', 0.0)))
        elif msg_type == 'set_moving':
            self._set_moving(bool(msg.get('enabled', False)))
        elif msg_type == 'set_active':
            self._set_active(bool(msg.get('active', False)))
        elif msg_type == 'switch_mode':
            self._control_mode = int(msg.get('mode', 1))
            if self._control_mode == 1:
                self._set_moving(False)
        elif msg_type == 'direct_cmd':
            if self._control_mode != 0:
                return
            twist = Twist()
            twist.linear.x = float(msg.get('x', 0.0))
            twist.linear.y = float(msg.get('y', 0.0))
            twist.angular.z = float(msg.get('z', 0.0))
            self._cmd_pub.publish(twist)
            self._last_cmd = twist
        elif msg_type == 'action_cmd':
            action = str(msg.get('action', '')).strip()
            if not action:
                return
            payload = json.dumps({'action': action, 'params': msg.get('params', {})})
            self._action_pub.publish(String(data=payload))
            self.get_logger().info(f'Web action_cmd -> SDK: {action}')

    def _broadcast(self, payload: Dict) -> None:
        text = json.dumps(payload)
        dead = []
        with self._ws_lock:
            for client in self._ws_clients:
                try:
                    _send_ws_text(client, text)
                except OSError:
                    dead.append(client)
            for client in dead:
                self._ws_clients.discard(client)
                try:
                    client.close()
                except OSError:
                    pass

    def _run_http(self) -> None:
        ThreadingHTTPServer.allow_reuse_address = True
        try:
            self._http_server = ThreadingHTTPServer(
                (self._bind_host, self._http_port), _WebApiHandler,
            )
        except OSError as exc:
            self.get_logger().error(f'HTTP bind failed on {self._bind_host}:{self._http_port}: {exc}')
            return
        self._http_server.serve_forever(poll_interval=0.5)

    def _run_ws(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            server.bind((self._bind_host, self._ws_port))
        except OSError as exc:
            self.get_logger().error(f'WebSocket bind failed on {self._bind_host}:{self._ws_port}: {exc}')
            return
        server.listen(8)
        server.settimeout(0.5)
        while self._running and rclpy.ok():
            try:
                client, _addr = server.accept()
            except socket.timeout:
                continue
            threading.Thread(target=self._ws_client_loop, args=(client,), daemon=True).start()

    def _ws_client_loop(self, client: socket.socket) -> None:
        try:
            request = client.recv(4096).decode('utf-8', errors='replace')
            key = ''
            for line in request.split('\r\n'):
                if line.lower().startswith('sec-websocket-key:'):
                    key = line.split(':', 1)[1].strip()
                    break
            if not key:
                client.close()
                return
            accept = _ws_accept_key(key)
            handshake = (
                'HTTP/1.1 101 Switching Protocols\r\n'
                'Upgrade: websocket\r\n'
                'Connection: Upgrade\r\n'
                f'Sec-WebSocket-Accept: {accept}\r\n\r\n'
            )
            client.sendall(handshake.encode('utf-8'))
            with self._ws_lock:
                self._ws_clients.add(client)
            if self._telemetry:
                _send_ws_text(client, json.dumps(self._telemetry))
            while self._running and rclpy.ok():
                message = _recv_ws_frame(client)
                if message is None:
                    break
                if message:
                    self._handle_ws_message(message)
        except OSError:
            pass
        finally:
            with self._ws_lock:
                self._ws_clients.discard(client)
            try:
                client.close()
            except OSError:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = WebServerNode()
    if getattr(node, '_enabled', False):
        rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()