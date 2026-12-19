#!/usr/bin/env python3
"""Face geometry node: finds the face with MediaPipe (no tag) and turns the
current look (drawn on the iPad) into brush-tip poses.

Service  /plan_look  (makeup_interfaces/srv/PlanLook)
    -> for every drawn stroke, in order: product, brush_tip poses (base_link),
       approach pose and retreat pose.

Inputs
  /camera/camera/color/image_raw + camera_info   color image (MediaPipe runs here)
  /camera/camera/depth/image_rect_raw + camera_info   raw depth (works with our
      recorded bags too, which have no point cloud topic)
  /makeup_look (std_msgs/String, JSON)   new look from look_server (the iPad)
  TF: base_link <- camera_color_optical_frame, color <- depth optical frames

The look is anchored to the reference face (config/reference_face.json, the
image shown on the iPad) by face landmarks, so it follows the head if it has
moved since. All geometry lives in look_geometry.py (shared with the offline
bag test in tools/test_look_on_bag.py).

Publishes /stroke_markers so you can check every stroke in RViz before the
arm moves.
"""
import json
import os

import mediapipe as mp
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

from makeup_interfaces.srv import PlanLook
from makeup_robot import look_geometry as lg
from makeup_robot import skin_tone
from makeup_robot.common import T_from_transform, config_path, load_config, pose_from_T

MAX_FRAME_AGE_SEC = 2.0
COLORS = {'blush': (0.85, 0.31, 0.48), 'lipstick': (0.66, 0.09, 0.25)}


def image_to_numpy(msg):
    if msg.encoding in ('16UC1', 'mono16'):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'rgb8':
        return arr[:, :, ::-1].copy()
    return arr.copy()


class FaceGeometry(Node):
    def __init__(self):
        super().__init__('face_geometry')
        p = self.declare_parameter
        self.color_topic = p('color_topic', '/camera/camera/color/image_raw').value
        self.depth_topic = p('depth_topic', '/camera/camera/depth/image_rect_raw').value
        self.base_frame = p('base_frame', 'base_link').value
        self.look_path = os.path.expanduser(p('look_path', '~/.ros/makeup_look.json').value)

        cfg = load_config('face_offsets.yaml')
        # 'auto' = classic blush planned from the face alone (no iPad);
        # 'app'  = the look drawn on the iPad (falls back to auto until one arrives)
        self.mode = p('look_mode', cfg.get('look_mode', 'auto')).value
        self.auto_cfg = cfg.get('auto_look', {})
        self.products = cfg.get('products', {})
        self.tool_roll_deg = float(cfg.get('tool_roll_deg', 0.0))
        self.keep_out_mm = float(cfg.get('keep_out_mm', 15.0))   # blush stays this far from lips/eyes
        sh = cfg.get('blush_shift_mm', 0.0)                         # blush moved toward the nose
        self.blush_shift_mm = ({k: float(v) for k, v in sh.items()} if isinstance(sh, dict) else float(sh))
        self.normal_radius = cfg['stroke']['normal_radius']
        self.min_points = cfg['stroke']['min_points']
        self.reference = lg.load_json(config_path('reference_face.json'))
        self.look = self._load_look()
        self.get_logger().info(f'Look mode: {self.mode}')

        self.face_mesh = mp.solutions.face_mesh.FaceMesh(
            static_image_mode=True, max_num_faces=1, min_detection_confidence=0.3)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.color = self.depth = self.color_info = self.depth_info = None
        sub = self.create_subscription
        sub(Image, self.color_topic, lambda m: setattr(self, 'color', m), qos_profile_sensor_data)
        sub(Image, self.depth_topic, lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        sub(CameraInfo, self.color_topic.rsplit('/', 1)[0] + '/camera_info',
            lambda m: setattr(self, 'color_info', m), qos_profile_sensor_data)
        sub(CameraInfo, self.depth_topic.rsplit('/', 1)[0] + '/camera_info',
            lambda m: setattr(self, 'depth_info', m), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub(String, '/makeup_look', self._look_cb, latched)

        self.marker_pub = self.create_publisher(MarkerArray, '/stroke_markers', 1)
        # per-cheek skin tone (JSON) for job_queue's blush shade choice; latched: a late subscriber
        # still gets the last reading
        self.skin_pub = self.create_publisher(String, '/skin_tone',
                                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Move MoveIt's 'mannequin_back_of_head' box to wherever the face is today
        # (replaces the fixed box from obstacles.yaml after every plan).
        head = cfg.get('head_obstacle', {})
        self.head_from_face = bool(head.get('from_face', True))
        self.head_dims = {k: float(head[k]) for k in ('depth', 'width', 'height') if k in head}
        self.head_margin = float(head.get('margin', 0.02))
        self.scene_cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        # Re-send the last plan every second so RViz shows it even if the
        # MarkerArray display was added after planning.
        self._last_markers = None
        self.create_timer(1.0, self._republish_markers)
        self.create_service(PlanLook, '/plan_look', self._handle_plan_look)
        self.get_logger().info(f'face_geometry ready: look has {len(self.look["strokes"])} strokes')

    # ------------------------------------------------------------------
    # Look
    # ------------------------------------------------------------------
    def auto(self):
        a = self.auto_cfg
        return lg.auto_look(self.reference['landmarks'],
                            strokes_per_cheek=int(a.get('strokes_per_cheek', 3)),
                            spread=float(a.get('spread', 0.16)), start=float(a.get('start', -0.15)),
                            end=float(a.get('end', 0.95)), lips=bool(a.get('lips', False)))

    def _load_look(self):
        if self.mode == 'app' and os.path.exists(self.look_path):
            self.get_logger().info(f'Loading the last iPad look from {self.look_path}')
            return lg.load_json(self.look_path)
        self.get_logger().info('Using the automatic look (classic blush from face landmarks)')
        return self.auto()

    def _look_cb(self, msg):
        try:
            look = json.loads(msg.data)
            assert isinstance(look.get('strokes'), list)
        except (ValueError, AssertionError):
            self.get_logger().error('Ignoring a malformed look on /makeup_look')
            return
        if self.mode != 'app':
            self.get_logger().info('Got a look from the iPad, but look_mode is auto: ignoring it '
                                   '(run with -p look_mode:=app to use it)')
            return
        self.look = look
        self.get_logger().info(f'New look from the iPad: {len(look["strokes"])} strokes')

    # ------------------------------------------------------------------
    # Service
    # ------------------------------------------------------------------
    def _handle_plan_look(self, request, response):
        response.success = False
        try:
            plans = self.plan()
        except RuntimeError as e:
            response.message = str(e)
            self.get_logger().error(response.message)
            return response
        usable = [p for p in plans if p['tip_Ts']]
        skipped = len(plans) - len(usable)
        for p in usable:
            arr = PoseArray()
            arr.header.frame_id = self.base_frame
            arr.header.stamp = self.get_clock().now().to_msg()
            arr.poses = [pose_from_T(T) for T in p['tip_Ts']]
            response.products.append(p['product'])
            response.strokes.append(arr)
            response.approaches.append(pose_from_T(p['approach_T']))
            response.retreats.append(pose_from_T(p['retreat_T']))
        response.success = bool(usable)
        response.message = (f'{len(usable)} strokes planned'
                            + (f', {skipped} skipped (off the face or no depth)' if skipped else ''))
        self.get_logger().info(response.message)
        # D10 02:06: the dark cheek's strokes came out as short dabs (4-5 of 6 pieces); log per stroke
        # how many of its points were cut and why, so the next log says which one it is.
        for k, p in enumerate(plans):
            n = p.get('n_points')
            if n:
                self.get_logger().info(
                    f'STROKE {k + 1}: {len(p["tip_Ts"])}/{n} points kept, '
                    f'{p.get("length_m", 0.0) * 1000:.0f} mm long (cut: keep-out {p.get("cut_keepout", 0)}, '
                    f'no depth {p.get("cut_depth", 0)}, no surface {p.get("cut_patch", 0)})')
        self.publish_markers(usable)
        return response

    def lookup(self, target, source, stamp=None):
        try:
            return T_from_transform(self.tf_buffer.lookup_transform(target, source, stamp or Time()))
        except TransformException as e:
            raise RuntimeError(f'No transform {target} <- {source}: {e}')

    def plan(self):
        if None in (self.color, self.depth, self.color_info, self.depth_info):
            raise RuntimeError('Waiting for color + depth images and camera_info from the RealSense')
        age = (self.get_clock().now() - Time.from_msg(self.color.header.stamp)).nanoseconds / 1e9
        if abs(age) > MAX_FRAME_AGE_SEC:
            self.get_logger().warn(f'Color frame is {age:.1f}s old (fine for a bag played with --clock)')
        color = image_to_numpy(self.color)
        depth = image_to_numpy(self.depth).astype(np.float32) * 0.001   # mm -> m
        Kc = np.array(self.color_info.k).reshape(3, 3)
        Kd = np.array(self.depth_info.k).reshape(3, 3)

        landmarks = lg.detect_landmarks(color, self.face_mesh)
        if landmarks is None:
            raise RuntimeError('MediaPipe found no face in the color image (tried it turned 0/90/180/270 deg)')
        turn = getattr(lg.detect_landmarks, 'last_turn', 0)
        if turn:
            self.get_logger().info(f'Face found with the image turned {turn} deg (head lying or tilted)')
        color_frame = self.color.header.frame_id
        T_base_color = self.lookup(self.base_frame, color_frame)
        T_color_depth = self.lookup(color_frame, self.depth.header.frame_id)
        reg = lg.register_depth(depth, Kd, Kc, T_color_depth, color.shape)
        self.log_skin_tone(color, landmarks, reg, Kc, T_base_color)
        if self.head_from_face:
            self.update_head_obstacle(lg.head_box(reg, landmarks, Kc, T_base_color,
                                                  dims=self.head_dims, margin=self.head_margin))
        return lg.plan_look(self.look, self.reference, landmarks, reg, Kc, T_base_color,
                            products=self.products, normal_radius=self.normal_radius,
                            min_points=self.min_points, tool_roll_deg=self.tool_roll_deg,
                            keep_out_mm=self.keep_out_mm,
                            blush_shift_mm=self.blush_shift_mm)

    def log_skin_tone(self, color, landmarks, reg=None, Kc=None, T_base_color=None):
        """Skin tone per cheek: logged, and published on /skin_tone (JSON: each cheek's ITA, class
        and 3D centre in base_link) so job_queue can pick the blush pan per cheek. Never stops
        planning."""
        try:
            r = skin_tone.estimate(color, landmarks)
        except Exception as e:                       # noqa: BLE001
            self.get_logger().warn(f'SKIN TONE: could not measure ({e})')
            return
        try:
            self.publish_skin_tone(r, landmarks, reg, Kc, T_base_color)
        except Exception as e:                       # noqa: BLE001
            self.get_logger().warn(f'SKIN TONE: could not publish ({e})')
        if r is None:
            self.get_logger().warn(skin_tone.describe(None))
            return
        names = {'right_cheek': 'right cheek', 'left_cheek': 'left cheek', 'forehead': 'forehead'}
        for key, ita in r['per_patch'].items():
            self.get_logger().info(f'SKIN TONE {names.get(key, key):12s}: ITA {ita:5.1f} deg -> '
                                   f'{skin_tone.ita_class(ita)}')
        self.get_logger().info(skin_tone.describe(r))

    def publish_skin_tone(self, r, landmarks, reg, Kc, T_base_color):
        cheeks = []
        if r is not None and reg is not None:
            z_ref = lg.face_depth(reg, landmarks)
            for name in ('right_cheek', 'left_cheek'):
                if name not in r['per_patch'] or z_ref is None:
                    continue
                px = np.asarray(landmarks, float)[skin_tone.PATCHES[name]].mean(axis=0)
                z = lg.depth_at(reg, px, z_ref) or z_ref
                p = T_base_color @ np.append(lg.deproject(px, z, Kc), 1.0)
                ita = r['per_patch'][name]
                cheeks.append({'name': name, 'ita': ita, 'class': skin_tone.ita_class(ita),
                               'xyz': [round(float(v), 4) for v in p[:3]]})
        self.skin_pub.publish(String(data=json.dumps({'cheeks': cheeks})))

    def update_head_obstacle(self, box):
        if box is None:
            self.get_logger().warn('Could not place the head box from the face '
                                   '(no depth on the face): keeping obstacles.yaml')
            return
        if not self.scene_cli.service_is_ready():
            self.get_logger().warn('/apply_planning_scene not ready: head box not updated')
            return
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = box['R'], box['center']
        co = CollisionObject()
        co.id, co.operation = 'mannequin_back_of_head', CollisionObject.ADD
        co.header.frame_id = self.base_frame
        co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                            dimensions=[float(v) for v in box['size']]))
        co.primitive_poses.append(pose_from_T(T))
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects.append(co)
        self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))
        if box.get('guessed'):
            names = {1: 'nose', 10: 'forehead', 152: 'chin', 234: 'right face edge', 454: 'left face edge'}
            self.get_logger().warn('Head box: no depth at ' + ', '.join(names.get(i, str(i)) for i in box['guessed'])
                                   + '; used a typical depth there instead')
        c, sz = box['center'], box['size']
        self.get_logger().info(f'Head box moved to the face: center ({c[0]:.2f}, {c[1]:.2f}, '
                               f'{c[2]:.2f}) m, size {sz[0]:.2f} x {sz[1]:.2f} x {sz[2]:.2f} m, '
                               f'head_dist={float((c[0] ** 2 + c[1] ** 2) ** 0.5):.2f} m from the base')

    # ------------------------------------------------------------------
    # RViz
    # ------------------------------------------------------------------
    def publish_markers(self, plans):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        stamp = self.get_clock().now().to_msg()
        for k, p in enumerate(plans):
            r, g, b = COLORS.get(p['product'], (1.0, 1.0, 1.0))
            line = Marker()
            line.header.frame_id, line.header.stamp = self.base_frame, stamp
            line.ns, line.id, line.type, line.action = 'stroke', k, Marker.LINE_STRIP, Marker.ADD
            line.scale.x = 0.002
            line.color.r, line.color.g, line.color.b, line.color.a = r, g, b, 1.0
            line.points = [Point(x=float(s[0]), y=float(s[1]), z=float(s[2])) for s in p['surface']]
            arr.markers.append(line)
            for i, T in enumerate(p['tip_Ts'][::3]):          # every third brush pose
                m = Marker()
                m.header.frame_id, m.header.stamp = self.base_frame, stamp
                m.ns, m.id, m.type, m.action = f'brush_{k}', i, Marker.ARROW, Marker.ADD
                start = T[:3, 3] - 0.02 * T[:3, 2]
                m.points = [Point(x=float(a), y=float(b_), z=float(c)) for a, b_, c in (start, T[:3, 3])]
                m.scale.x, m.scale.y, m.scale.z = 0.0015, 0.003, 0.003
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.8
                arr.markers.append(m)
        self._last_markers = arr
        self.marker_pub.publish(arr)

    def _republish_markers(self):
        if self._last_markers is not None:
            self.marker_pub.publish(self._last_markers)


def main():
    rclpy.init()
    node = FaceGeometry()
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
