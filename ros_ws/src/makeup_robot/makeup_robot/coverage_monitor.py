#!/usr/bin/env python3
"""Coverage monitor: measures how much blush each cheek has (closed-loop blush).

Services (std_srvs/Trigger; the answer is JSON in `message`):
  /coverage/baseline   bare cheeks, before the first stroke. Also freezes the
                       camera's auto white balance so colors stay comparable.
  /coverage/measure    after a pass: per cheek delta / frac (see coverage.py)
                       and which cheek each planned blush stroke is on.

Both must be called at the camera (look) pose, after the arm has settled.
The painted regions come from /stroke_markers (what face_geometry planned), so
they match the strokes actually drawn, from the auto look or the iPad.

Every call publishes /coverage/debug_image (regions drawn on the image) and saves
it to ~/.ros/coverage/ for the presentation.
"""
import json
import os
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from makeup_robot import coverage as cov
from makeup_robot import look_geometry as lg
from makeup_robot.common import T_from_transform, load_config

BLUSH_RGB = (0.85, 0.31, 0.48)     # face_geometry's marker color for blush strokes
MAX_FRAME_AGE_SEC = 1.0


def image_to_numpy(msg):
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    return arr[:, :, ::-1].copy() if msg.encoding == 'rgb8' else arr.copy()


def numpy_to_image(bgr, frame_id, stamp):
    msg = Image()
    msg.header.frame_id, msg.header.stamp = frame_id, stamp
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding, msg.step = 'bgr8', bgr.shape[1] * 3
    msg.data = np.ascontiguousarray(bgr).tobytes()
    return msg


class CoverageMonitor(Node):
    def __init__(self):
        super().__init__('coverage_monitor')
        p = self.declare_parameter
        self.color_topic = p('color_topic', '/camera/camera/color/image_raw').value
        self.base_frame = p('base_frame', 'base_link').value
        self.camera_node = p('camera_node', '/camera/camera').value
        self.save_dir = os.path.expanduser(p('save_dir', '~/.ros/coverage').value)
        self.cfg = {**cov.DEFAULTS, **(load_config('robot.yaml').get('coverage') or {})}

        self.face_mesh = mp.solutions.face_mesh.FaceMesh(
            static_image_mode=True, max_num_faces=1, min_detection_confidence=0.3)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.color = self.info = None
        self.strokes = []          # blush surface lines (Nx3, base_link), plan order
        self.n_planned = 0         # all strokes in the plan (blush + others)
        self.stroke_products = []
        self.baseline = None

        self.create_subscription(Image, self.color_topic, lambda m: setattr(self, 'color', m),
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.color_topic.rsplit('/', 1)[0] + '/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(MarkerArray, '/stroke_markers', self._markers_cb, 1)
        self.debug_pub = self.create_publisher(Image, '/coverage/debug_image', 1)
        self.param_cli = self.create_client(SetParameters, self.camera_node + '/set_parameters')
        self.create_service(Trigger, '/coverage/baseline', self._baseline_cb)
        self.create_service(Trigger, '/coverage/measure', self._measure_cb)
        os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info('coverage_monitor ready (/coverage/baseline, /coverage/measure)')

    # ------------------------------------------------------------------
    def _markers_cb(self, msg):
        lines = sorted((m for m in msg.markers if m.ns == 'stroke' and m.type == Marker.LINE_STRIP),
                       key=lambda m: m.id)
        if not lines:
            return
        is_blush = [bool(np.allclose([m.color.r, m.color.g, m.color.b], BLUSH_RGB, atol=0.02))
                    for m in lines]
        self.n_planned = len(lines)
        self.stroke_products = ['blush' if b else 'other' for b in is_blush]
        self.strokes = [np.array([[q.x, q.y, q.z] for q in m.points])
                        for m, b in zip(lines, is_blush) if b]

    def freeze_white_balance(self):
        if not self.cfg.get('lock_white_balance', True):
            return
        if not self.param_cli.service_is_ready():
            self.get_logger().warn(f'{self.camera_node}/set_parameters not available: white balance '
                                   'stays automatic (forehead reference still corrects most of it)')
            return
        prm = Parameter(name='rgb_camera.enable_auto_white_balance',
                        value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False))
        fut = self.param_cli.call_async(SetParameters.Request(parameters=[prm]))
        fut.add_done_callback(lambda f: self.get_logger().info(
            'White balance frozen for the coverage check' if f.result() and f.result().results
            and f.result().results[0].successful else
            'Could not freeze white balance (parameter refused); forehead reference still used'))

    # ------------------------------------------------------------------
    def snapshot(self):
        """(bgr, lab, landmarks, cheek masks, forehead mask, stroke sides, how)."""
        if self.color is None or self.info is None:
            raise RuntimeError('no color image / camera_info yet')
        age = (self.get_clock().now() - Time.from_msg(self.color.header.stamp)).nanoseconds / 1e9
        if abs(age) > MAX_FRAME_AGE_SEC:
            self.get_logger().warn(f'color frame is {age:.1f}s old')
        bgr = image_to_numpy(self.color)
        landmarks = lg.detect_landmarks(bgr, self.face_mesh)
        if landmarks is None:
            raise RuntimeError('MediaPipe found no face')
        K = np.array(self.info.k).reshape(3, 3)
        sides, how = [], 'planned strokes'
        if self.strokes:
            try:
                T = T_from_transform(self.tf_buffer.lookup_transform(
                    self.base_frame, self.color.header.frame_id, Time()))
            except TransformException as e:
                raise RuntimeError(f'no transform {self.base_frame} <- camera: {e}')
            masks, sides = cov.stroke_masks(self.strokes, T, K, bgr.shape, landmarks,
                                            float(self.cfg['brush_width_m']))
            if not all(m.any() for s, m in masks.items() if s in sides):
                masks, how = cov.fallback_masks(landmarks, bgr.shape), 'landmark boxes (strokes off-image)'
            else:
                masks = {s: m for s, m in masks.items() if s in sides}
        else:
            masks, how = cov.fallback_masks(landmarks, bgr.shape), 'landmark boxes (no plan yet)'
        fh = cov.forehead_mask(landmarks, bgr.shape)
        return bgr, cov.to_lab(bgr), landmarks, masks, fh, sides, how

    def stroke_sides_all(self, blush_sides):
        """Side for every planned stroke (plan order); None for non-blush ones."""
        it = iter(blush_sides)
        return [next(it, None) if p == 'blush' else None for p in self.stroke_products]

    def debug_image(self, bgr, masks, fh, stats, tag):
        img = bgr.copy()
        for side, m in masks.items():
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnts, -1, (255, 0, 255), 2)
            s = stats.get(side)
            if s and cnts:
                x, y, _, _ = cv2.boundingRect(np.vstack(cnts))
                txt = f'{side}: ' + (f'delta {s["delta"]:+.1f} frac {s["frac"]:.2f}' if 'delta' in s
                                     else f'rel {s["rel_median"]:+.1f}')
                cv2.putText(img, txt, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                            (255, 255, 255), 2, cv2.LINE_AA)
        cnts, _ = cv2.findContours(fh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnts, -1, (0, 255, 255), 2)
        self.debug_pub.publish(numpy_to_image(img, self.color.header.frame_id, self.color.header.stamp))
        path = os.path.join(self.save_dir, time.strftime('%Y-%m-%d_%H-%M-%S') + f'_{tag}.jpg')
        cv2.imwrite(path, img)
        return path

    # ------------------------------------------------------------------
    def _baseline_cb(self, request, response):
        response.success = False
        try:
            bgr, lab, _, masks, fh, sides, how = self.snapshot()
            stats = cov.region_stats(lab, masks, fh, self.cfg)
        except RuntimeError as e:
            response.message = json.dumps({'error': str(e)})
            self.get_logger().error(f'COVERAGE baseline failed: {e}')
            return response
        self.baseline = stats
        self.freeze_white_balance()
        path = self.debug_image(bgr, masks, fh, stats, 'baseline')
        out = {s: (stats[s]['rel_median'] if stats.get(s) else None) for s in cov.SIDES}
        response.success = True
        response.message = json.dumps({'baseline': out, 'stroke_sides': self.stroke_sides_all(sides),
                                       'regions': how})
        self.get_logger().info(f'COVERAGE baseline right={out.get("right")} left={out.get("left")} '
                               f'(cheek a* minus forehead a*), regions: {how}, image {path}')
        return response

    def _measure_cb(self, request, response):
        response.success = False
        if self.baseline is None:
            response.message = json.dumps({'error': 'no baseline yet'})
            return response
        try:
            bgr, lab, _, masks, fh, sides, how = self.snapshot()
            stats = cov.region_stats(lab, masks, fh, self.cfg, baseline=self.baseline)
        except RuntimeError as e:
            response.message = json.dumps({'error': str(e)})
            self.get_logger().error(f'COVERAGE measure failed: {e}')
            return response
        path = self.debug_image(bgr, masks, fh, stats, 'measure')
        out = {s: ({'delta': stats[s].get('delta'), 'frac': stats[s].get('frac')}
                   if stats.get(s) else None) for s in cov.SIDES}
        response.success = True
        response.message = json.dumps({'cheeks': out, 'stroke_sides': self.stroke_sides_all(sides),
                                       'regions': how})
        self.get_logger().info('COVERAGE measure ' + ' '.join(
            f'{s}: delta={v["delta"]:+.2f} frac={v["frac"]:.2f}' if v and v['delta'] is not None
            else f'{s}: n/a' for s, v in out.items()) + f', image {path}')
        return response


def main():
    rclpy.init()
    node = CoverageMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
