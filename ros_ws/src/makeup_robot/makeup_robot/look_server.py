#!/usr/bin/env python3
"""Serves the iPad look planner and passes drawn looks to the robot.

Open  http://<robot computer IP>:8080  on the iPad (same network).
  GET  /        the drawing app (web/index.html)
  GET  /ping    "makeup-robot" (the app uses this to switch to "Send to robot")
  POST /look    a look as JSON -> checked, saved to ~/.ros/makeup_look.json,
                and published on /makeup_look (latched) for face_geometry.

Find the IP with `hostname -I` on the robot computer. If the iPad can't reach
it (campus Wi-Fi often blocks this), use "Copy look" in the app and paste the
text into ~/.ros/makeup_look.json instead.
"""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

MAX_BODY = 2_000_000
PRODUCTS = {'blush', 'lipstick'}


def validate(look):
    """Raise ValueError unless `look` is a well-formed look."""
    strokes = look.get('strokes') if isinstance(look, dict) else None
    if not isinstance(strokes, list) or not strokes:
        raise ValueError('look has no strokes')
    if len(strokes) > 200:
        raise ValueError('too many strokes')
    for i, s in enumerate(strokes):
        if s.get('product') not in PRODUCTS:
            raise ValueError(f'stroke {i + 1}: unknown product')
        pts = s.get('points')
        if not isinstance(pts, list) or not pts or len(pts) > 5000:
            raise ValueError(f'stroke {i + 1}: bad points')
        for p in pts:
            if not (isinstance(p, list) and len(p) == 2
                    and all(isinstance(v, (int, float)) for v in p)):
                raise ValueError(f'stroke {i + 1}: bad point')


class LookServer(Node):
    def __init__(self):
        super().__init__('look_server')
        self.port = int(self.declare_parameter('port', 8080).value)
        self.look_path = os.path.expanduser(
            self.declare_parameter('look_path', '~/.ros/makeup_look.json').value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/makeup_look', latched)
        page = os.path.join(get_package_share_directory('makeup_robot'), 'web', 'index.html')
        with open(page, 'rb') as f:
            self.page = f.read()

        node = self

        class Handler(BaseHTTPRequestHandler):
            def _send(self, code, body, ctype='text/plain; charset=utf-8'):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    self._send(200, node.page, 'text/html; charset=utf-8')
                elif self.path == '/ping':
                    self._send(200, b'makeup-robot')
                else:
                    self._send(404, b'not found')

            def do_POST(self):
                if self.path != '/look':
                    return self._send(404, b'not found')
                n = int(self.headers.get('Content-Length', 0))
                if n <= 0 or n > MAX_BODY:
                    return self._send(413, b'look too large')
                try:
                    look = json.loads(self.rfile.read(n))
                    validate(look)
                except ValueError as e:
                    return self._send(400, str(e).encode())
                node.accept(look)
                self._send(200, f'ok, {len(look["strokes"])} strokes'.encode())

            def log_message(self, fmt, *args):
                node.get_logger().debug(fmt % args)

        self.httpd = ThreadingHTTPServer(('0.0.0.0', self.port), Handler)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f'Look planner at http://<this computer>:{self.port}  '
                               '(find the IP with `hostname -I`)')

    def accept(self, look):
        os.makedirs(os.path.dirname(self.look_path), exist_ok=True)
        with open(self.look_path, 'w', encoding='utf-8') as f:
            json.dump(look, f)
        self.pub.publish(String(data=json.dumps(look)))
        self.get_logger().info(f'New look: {len(look["strokes"])} strokes, saved to {self.look_path}')


def main():
    rclpy.init()
    node = LookServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
