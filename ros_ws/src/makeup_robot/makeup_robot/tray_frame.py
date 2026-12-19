#!/usr/bin/env python3
"""Tray frame: finds the makeup tray from ArUco tags 14 and 15 and publishes
where the blush pan is. Tag 16 sits next to the brush hole (always visible), so the
ArUco node's ar_marker_16 frame is a close-up reference for the brush holder.

TF published (parent base_link):
  tray        origin = midpoint of tags 14 and 15
              x = from tag 14 toward tag 15
              z = up, out of the tray (average of the two tag normals)
              y = z cross x
  blush_pan   tray + `blush_offset` (center of the blush, at the top of the powder)

Topics:
  /tray/brush_present  std_msgs/Bool  brush in its holder? From the camera: the hole next
                                      to tag 16 shows white (paper towel under the tray)
                                      when empty, and the brush when it is in. Published
                                      only when the answer is clear (tag 16 in view).
  /tray/hole_white     std_msgs/Float32  share of white pixels in the hole (for tuning)
  /tray/visible        std_msgs/Bool  tray seen in the last `max_tag_age` s

The direction from tag to tag gives the tray's angle over a ~10 cm baseline, which is
much steadier than either small tag's own orientation. If only one tag is in view,
the tray is placed from that tag and how it sat relative to the tray the last time
both were seen. The pose is lightly smoothed. Settings: `tray:` in config/robot.yaml.

Needs the ArUco node: launch with use_aruco:=true.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from ros2_aruco_interfaces.msg import ArucoMarkers
from makeup_robot.common import T_from_pose, T_from_transform, load_config, make_T, transform_from_T

DEFAULTS = {
    'tag_a': 14, 'tag_b': 15, 'presence_tag': None,
    # Brush-in-holder check from the camera (hole next to tag 16):
    'hole_tag': 16,
    'hole_offset': [0.002, 0.042, 0.0], # hole center from tag 16's center, along the TRAY's axes (m)
    'hole_radius': 0.008,               # m, sampled disc (inside the ~1.5 cm rim radius)
    'white_s_max': 110,                 # HSV saturation: towel ~60-90, tray 255, painted handle ~150-200
    'white_rel_v': 0.66,                # brightness >= this x tag 16's white border = white
                                        # (towel ~0.76, brush end grain ~0.57; adapts to lighting)
    'empty_frac': 0.5,                  # >= this share white -> holder empty
    'present_frac': 0.2,                # <= this share white -> brush in
    'stable_checks': 3,                 # same answer this many times in a row (2/s) before it counts
    'baseline_m': 0.1016,                    # tag 14 center -> tag 15 center
    'blush_offset': [0.0, -0.0889, 0.019],   # in the tray frame (m)
    'blush_offset_2': None,                  # second pan (frame blush_pan_2); None = no second pan
    'smoothing': 0.3,                        # 0..1, weight of each new measurement
    'max_tag_age': 0.5,                      # s
    'baseline_tol': 0.01,                    # warn if measured baseline is off by more (m)
}


def orthonormal(x, z):
    """Rotation matrix with x along `x` and z as close to `z` as possible."""
    x = x / np.linalg.norm(x)
    z = z - np.dot(z, x) * x
    z /= np.linalg.norm(z)
    return np.column_stack([x, np.cross(z, x), z])


class TrayFrame(Node):
    def __init__(self):
        super().__init__('tray_frame')
        self.cfg = {**DEFAULTS, **(load_config('robot.yaml').get('tray') or {})}
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)
        self.present_pub = self.create_publisher(Bool, '/tray/brush_present', 10)
        self.visible_pub = self.create_publisher(Bool, '/tray/visible', 10)
        self.create_subscription(ArucoMarkers, '/aruco_markers', self._markers_cb, 10)
        self.white_pub = self.create_publisher(Float32, '/tray/hole_white', 10)
        color = self.declare_parameter('color_topic', '/camera/camera/color/image_raw').value
        self.color = self.info = None
        self.T_cam_hole_tag = None     # latest tag 16 pose in the camera frame
        self.hole_tag_time = None
        self.brush_state = None
        self.T_base_cam = None
        self._pending, self._pending_n = None, 0
        self.create_subscription(Image, color, lambda m: setattr(self, 'color', m), 1)
        self.create_subscription(CameraInfo, color.rsplit('/', 1)[0] + '/camera_info',
                                 lambda m: setattr(self, 'info', m), 1)
        self.create_timer(0.5, self._check_hole)
        # Lock: keep the tray where it was seen from the look pose. Without it, close-up
        # views while the arm moves (or while free-driving to teach the grasp) shift the
        # estimate, because the camera mount calibration error differs per viewpoint.
        self.locked = False
        self.create_service(Trigger, '/tray/lock', self._lock_cb)
        self.create_service(Trigger, '/tray/unlock', self._unlock_cb)

        self.T_tray = None            # smoothed base_link -> tray
        self.T_tag_tray = {}          # tag id -> (tag -> tray), learned when both tags are seen
        self.last_seen = {}           # tag id -> node time (s)
        self.last_tray_time = None
        self._baseline_warned = False
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f'tray_frame ready: tags {self.cfg["tag_a"]}/{self.cfg["tag_b"]}, presence tag '
            f'{self.cfg["presence_tag"]}, blush offset {self.cfg["blush_offset"]} m'
            + (f', second pan {self.cfg["blush_offset_2"]} m' if self.cfg.get('blush_offset_2') else ''))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _markers_cb(self, msg):
        t = self.now()
        try:
            T_base_cam = T_from_transform(self.tf_buffer.lookup_transform(
                self.base_frame, msg.header.frame_id, Time()))
        except TransformException as e:
            self.get_logger().warn(f'No transform {self.base_frame} <- {msg.header.frame_id}: {e}',
                                   throttle_duration_sec=5.0)
            return
        tags = {}
        for mid, pose in zip(msg.marker_ids, msg.poses):
            self.last_seen[int(mid)] = t
            if int(mid) == self.cfg['hole_tag']:
                self.T_cam_hole_tag, self.hole_tag_time = T_from_pose(pose), t
                self.T_base_cam = T_base_cam
            tags[int(mid)] = T_base_cam @ T_from_pose(pose)
        a, b = self.cfg['tag_a'], self.cfg['tag_b']
        if a in tags and b in tags:
            Ta, Tb = tags[a], tags[b]
            pa, pb = Ta[:3, 3], Tb[:3, 3]
            base = float(np.linalg.norm(pb - pa))
            if abs(base - self.cfg['baseline_m']) > self.cfg['baseline_tol']:
                msg = (f'Tags {a}-{b} measured {base * 100:.1f} cm apart, expected '
                       f'{self.cfg["baseline_m"] * 100:.1f} cm: check the tag sizes in aruco_node.py '
                       'marker_size_map and baseline_m in robot.yaml')
                if not self._baseline_warned:     # one call per severity (rclpy rule)
                    self.get_logger().warn(msg)
                else:
                    self.get_logger().debug(msg)
                self._baseline_warned = True
            z = Ta[:3, 2] + Tb[:3, 2]
            T_meas = make_T(rot=orthonormal(pb - pa, z), trans=(pa + pb) / 2)
            self.T_tag_tray = {a: np.linalg.inv(Ta) @ T_meas, b: np.linalg.inv(Tb) @ T_meas}
        elif a in tags and a in self.T_tag_tray:
            T_meas = tags[a] @ self.T_tag_tray[a]
        elif b in tags and b in self.T_tag_tray:
            T_meas = tags[b] @ self.T_tag_tray[b]
        else:
            return
        self.last_tray_time = t
        if self.locked:
            return
        self.T_tray = T_meas if self.T_tray is None else self.blend(self.T_tray, T_meas)

    def _lock_cb(self, request, response):
        if self.T_tray is None:
            response.success, response.message = False, 'tray not seen yet (tags 14/15 in view?)'
            return response
        self.locked = True
        p = self.T_tray[:3, 3]
        response.success = True
        response.message = f'tray locked at {p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f} (base_link)'
        self.get_logger().info('TRAY LOCKED: ' + response.message)
        return response

    def _unlock_cb(self, request, response):
        self.locked = False
        response.success, response.message = True, 'tray follows the tags again'
        self.get_logger().info('TRAY UNLOCKED')
        return response

    def blend(self, T_old, T_new):
        """Exponential smoothing of a pose (position lerp, rotation slerp)."""
        w = float(self.cfg['smoothing'])
        rots = R.from_matrix([T_old[:3, :3], T_new[:3, :3]])
        rot = R.from_rotvec(w * (rots[1] * rots[0].inv()).as_rotvec()) * rots[0]
        return make_T(rot=rot.as_matrix(), trans=(1 - w) * T_old[:3, 3] + w * T_new[:3, 3])

    def _tick(self):
        t = self.now()
        visible = self.last_tray_time is not None and t - self.last_tray_time < self.cfg['max_tag_age']
        self.visible_pub.publish(Bool(data=bool(visible)))
        if self.T_tray is None:
            return
        # Keep publishing the last good pose: the tray doesn't move when the camera looks away.
        stamp = self.get_clock().now().to_msg()
        T_blush = self.T_tray @ make_T(trans=self.cfg['blush_offset'])
        msgs = [transform_from_T(self.T_tray, self.base_frame, 'tray'),
                transform_from_T(T_blush, self.base_frame, 'blush_pan')]
        if self.cfg.get('blush_offset_2') is not None:
            T_blush2 = self.T_tray @ make_T(trans=self.cfg['blush_offset_2'])
            msgs.append(transform_from_T(T_blush2, self.base_frame, 'blush_pan_2'))
        for m in msgs:
            m.header.stamp = stamp
        self.tf_pub.sendTransform(msgs)
        if visible and self.cfg['presence_tag'] is not None:
            seen16 = t - self.last_seen.get(self.cfg['presence_tag'], -1e9) < self.cfg['max_tag_age']
            self.present_pub.publish(Bool(data=not seen16))


    # ------------------------------------------------------------------
    def hole_white_fraction(self):
        """Share of white pixels in the hole next to tag 16, or None if not visible."""
        if (self.color is None or self.info is None or self.T_cam_hole_tag is None
                or self.now() - self.hole_tag_time > self.cfg['max_tag_age']):
            return None
        K = np.array(self.info.k).reshape(3, 3)
        # Frame for the check: tag 16's CENTER (its position is reliable) with the TRAY's
        # axes (from tags 14/15, steady). A 1 in tag's own tilt can flip between two
        # answers, which threw the disc off the hole (D8 01:20: in/out flip-flopping).
        T_P = self.T_cam_hole_tag.copy()
        if self.T_tray is not None and self.T_base_cam is not None:
            T_P[:3, :3] = self.T_base_cam[:3, :3].T @ self.T_tray[:3, :3]
        ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        r = float(self.cfg['hole_radius'])
        ring = np.column_stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(ang), np.ones_like(ang)])
        ring_tag = ring + np.r_[self.cfg['hole_offset'], 0.0]
        pts = (T_P @ ring_tag.T).T
        if np.any(pts[:, 2] <= 0.05):
            return None

        def to_px(P):
            q = (T_P @ np.asarray(P, float).T).T
            return np.round((q[:, :3] @ K.T)[:, :2] / q[:, 2:3]).astype(np.int32)
        m = self.color
        arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        bgr = arr[:, :, ::-1] if m.encoding == 'rgb8' else arr
        hsv_img = cv2.cvtColor(np.ascontiguousarray(bgr[:, :, :3]), cv2.COLOR_BGR2HSV)
        hole = np.zeros((m.height, m.width), np.uint8)
        cv2.fillPoly(hole, [to_px(ring_tag)], 255)
        if hole.sum() < 255 * 20:
            return None
        # Reference white: the tag's own white border (between the black square's edge
        # and ~0.12 tag sizes out), so the threshold follows the lighting.
        half = 0.5 * 0.0254 if self.cfg['hole_tag'] == 16 else 0.5 * 0.0381
        sq = lambda e: [[-e, e, 0, 1], [e, e, 0, 1], [e, -e, 0, 1], [-e, -e, 0, 1]]
        border = np.zeros_like(hole)
        cv2.fillPoly(border, [to_px(sq(half * 1.27))], 255)
        cv2.fillPoly(border, [to_px(sq(half * 1.06))], 0)
        v_ref = float(np.median(hsv_img[border > 0][:, 2])) if border.any() else 255.0
        h = hsv_img[hole > 0]
        white = (h[:, 1] <= self.cfg['white_s_max']) & (h[:, 2] >= self.cfg['white_rel_v'] * v_ref)
        return float(white.mean())

    def _check_hole(self):
        frac = self.hole_white_fraction()
        if frac is None:
            return
        self.white_pub.publish(Float32(data=frac))
        if self.cfg['presence_tag'] is not None:
            return                       # the hidden-tag check is in use instead
        if frac >= self.cfg['empty_frac']:
            state = False
        elif frac <= self.cfg['present_frac']:
            state = True
        else:
            self._pending, self._pending_n = None, 0
            return                       # unclear (partly covered, glare): say nothing
        # Only count an answer after it repeats a few times in a row.
        self._pending_n = self._pending_n + 1 if state == self._pending else 1
        self._pending = state
        if self._pending_n < int(self.cfg['stable_checks']):
            return
        self.present_pub.publish(Bool(data=state))
        if state != self.brush_state:
            self.get_logger().info(f'BRUSH {"IN its holder" if state else "NOT in its holder"} '
                                   f'(hole {frac * 100:.0f}% white)')
            self.brush_state = state


def main():
    rclpy.init()
    node = TrayFrame()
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
