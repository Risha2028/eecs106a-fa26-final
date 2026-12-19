"""Live setup check: the camera image with the setup drawn on it, before a run. Nothing moves.

Team request D9 23:13: an RViz view that shows whether the tray rig and the head are placed where
the arm can work, while they are being moved. Publishes /setup_image (bgr8, RViz Image display):

  - face: box (green = head distance OK, red = too far / too close, with how far to move it), the
    planned blush sweeps on each cheek (auto look on the live landmarks) and each cheek's skin tone
  - tags 14 / 15 / 16: outlines; red when cut off at the image edge, banner when missing
  - tray targets: brush hole (grab), circular pan, hot pink pan: green when the arm can reach the
    pose the routine will ask for (IK at the grab / above / lift poses, rub approach with any of the
    loading rolls), red when not, with the distance from the robot base
  - reach arcs on the table (the brush hole works inside ~0.74 m) and the head band (0.62-0.70 m)
  - a banner at the bottom: READY, or the first thing to fix

and a terminal line every few seconds ("SETUP: ...").

Run:  ./scripts/go.sh use_aruco:=true setup_check:=true      (the routine does not start)
RViz: Add -> By topic -> /setup_image -> Image.

The reach checks run every check_period_s on a timer in the same thread as the drawing (an
unreachable pose costs MoveIt's 1 s IK timeout, so the image can pause for a moment then).
"""
import math
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros2_aruco_interfaces.msg import ArucoMarkers
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from makeup_robot import look_geometry as lg
from makeup_robot import skin_tone
from makeup_robot.common import T_from_transform, load_config, make_T, pose_from_T
from makeup_robot.ik import IKPlanner

GREEN, RED, ORANGE, YELLOW, WHITE, PINK = (60, 200, 60), (40, 40, 230), (0, 150, 255), \
    (0, 220, 255), (255, 255, 255), (180, 80, 255)
TAG_SIZES = {14: 0.0381, 15: 0.0381, 16: 0.0254}       # m, as in aruco_node's marker_size_map


def image_to_numpy(msg):
    if msg.encoding in ('16UC1', 'mono16'):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    return arr[:, :, ::-1].copy() if msg.encoding == 'rgb8' else arr[:, :, :3].copy()


def project(K, T_cam_base, pts_base):
    """N x 3 base_link points -> N x 2 pixels (NaN when behind the camera)."""
    P = np.c_[np.asarray(pts_base, float), np.ones(len(pts_base))] @ T_cam_base.T
    out = np.full((len(P), 2), np.nan)
    ok = P[:, 2] > 0.05
    out[ok, 0] = K[0, 0] * P[ok, 0] / P[ok, 2] + K[0, 2]
    out[ok, 1] = K[1, 1] * P[ok, 1] / P[ok, 2] + K[1, 2]
    return out


def label(img, text, org, color, scale=0.9):
    """Text with a dark box behind it, kept inside the image."""
    (w, h), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    x = int(min(max(org[0], 4), img.shape[1] - w - 4))
    y = int(min(max(org[1], h + 6), img.shape[0] - base - 4))
    cv2.rectangle(img, (x - 4, y - h - 6), (x + w + 4, y + base + 2), (20, 20, 20), -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def polyline(img, px, color, thick=3, closed=False):
    """Draw the finite runs of a pixel polyline (points behind the camera are NaN)."""
    run = []
    for p in list(px) + [np.array([np.nan, np.nan])]:
        if np.all(np.isfinite(p)) and abs(p[0]) < 1e5 and abs(p[1]) < 1e5:
            run.append(p)
            continue
        if len(run) >= 2:
            cv2.polylines(img, [np.round(run).astype(np.int32)], closed, color, thick, cv2.LINE_AA)
        run = []


class SetupCheck(Node):
    def __init__(self):
        super().__init__('setup_check')
        p = self.declare_parameter
        self.color_topic = p('color_topic', '/camera/camera/color/image_raw').value
        self.depth_topic = p('depth_topic', '/camera/camera/depth/image_rect_raw').value
        self.base_frame = p('base_frame', 'base_link').value
        self.out_scale = float(p('out_scale', 0.5).value)       # published image size
        self.cfg = load_config('robot.yaml')
        self.face_cfg = load_config('face_offsets.yaml')
        self.pk = self.cfg.get('pickup') or {}
        self.tray_cfg = self.cfg.get('tray') or {}
        sc = self.cfg.get('setup_check') or {}
        self.grab_reach_m = float(sc.get('grab_reach_m', 0.74))
        self.check_period = float(sc.get('check_period_s', 2.0))

        self.color = self.depth = self.color_info = self.depth_info = self.joints = None
        self.markers, self.markers_t = None, 0.0
        sub = self.create_subscription
        sub(Image, self.color_topic, lambda m: setattr(self, 'color', m), qos_profile_sensor_data)
        sub(Image, self.depth_topic, lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        sub(CameraInfo, self.color_topic.rsplit('/', 1)[0] + '/camera_info',
            lambda m: setattr(self, 'color_info', m), qos_profile_sensor_data)
        sub(CameraInfo, self.depth_topic.rsplit('/', 1)[0] + '/camera_info',
            lambda m: setattr(self, 'depth_info', m), qos_profile_sensor_data)
        sub(ArucoMarkers, '/aruco_markers', self._markers_cb, 10)
        sub(JointState, '/joint_states', lambda m: setattr(self, 'joints', m), 1)
        self.started = False                      # the routine started (Enter in go.sh): stop working
        sub(Bool, '/makeup/routine_started', self._started_cb, 1)
        self.pub = self.create_publisher(Image, '/setup_image', 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.face_mesh = mp.solutions.face_mesh.FaceMesh(
            static_image_mode=True, max_num_faces=1, min_detection_confidence=0.3)

        self.ik = IKPlanner()                     # its own node, as in job_queue
        # D10 01:05: with the tray where most grasp/roll options are unreachable, each failed IK waited
        # MoveIt's 1 s timeout on this thread; checks every 2 s then starved the /aruco_markers callback,
        # so the overlay said "tags 14/15 NOT seen" (and froze) while the tags were detected. A pose
        # that can be reached solves in milliseconds, so 0.1 s per try is plenty here.
        self.ik.ik_timeout_s = float(sc.get('ik_timeout_s', 0.1))
        self.results = {}                         # tray targets, replaced whole by each check
        self.status, self._last_status_log = [], 0.0
        # Same thread as the drawing, on a timer (D9 23:24: a background thread calling the IK node
        # crashed rclpy with "generator already executing" and the launch shut everything down).
        # An unreachable pose blocks for MoveIt's 1 s IK timeout, so the image can pause briefly.
        self.create_timer(self.check_period, self._check_tick)
        self.create_timer(0.5, self._draw)
        self.get_logger().info('SETUP CHECK running: RViz -> Add -> By topic -> /setup_image -> '
                               'Image. Nothing moves. Ctrl+C when everything is green.')

    # ---------------------------------------------------------------- inputs
    def _started_cb(self, msg):
        if msg.data and not self.started:
            self.started = True
            self.get_logger().info('SETUP CHECK: routine started; overlay and reach checks stopped')

    def _markers_cb(self, msg):
        self.markers, self.markers_t = msg, time.monotonic()

    def lookup(self, target, source):
        try:
            return T_from_transform(self.tf_buffer.lookup_transform(target, source, Time()))
        except TransformException:
            return None

    # ---------------------------------------------------------------- reach checks (timer)
    def _ik_ok(self, T_wrist):
        if self.joints is None:
            return False
        return self.ik.compute_ik_pose(self.joints, pose_from_T(T_wrist)) is not None

    def _check_tick(self):
        if self.started:
            return
        try:
            self.results = self._check_targets()
        except Exception as e:                           # noqa: BLE001
            self.get_logger().warn(f'SETUP: reach check failed ({e})', throttle_duration_sec=10.0)

    def _check_targets(self):
        T_tray = self.lookup(self.base_frame, 'tray')
        if T_tray is None:
            return {'tray': False}
        up, x = T_tray[:3, 2], T_tray[:3, 0]
        brush = np.asarray(self.cfg['brush_tip_in_wrist'], float)
        T_wt_inv = np.linalg.inv(make_T(trans=brush))
        out = {'tray': True, 'tray_T': T_tray, 'targets': []}

        # brush grab: grasp, 6 cm above, lift; as the routine does, also the grasp turned 180 deg
        g = self.pk.get('grasp_in_frame')
        if g and len(g) == 7:
            T_g = T_tray @ make_T(rot=R.from_quat(g[3:7]).as_matrix(), trans=g[:3])
            ok, how = False, ''
            for flip in (False, True):
                T = T_g @ make_T(rot=R.from_euler('z', np.pi).as_matrix()) if flip else T_g
                poses = [T]
                for h in (float(self.pk.get('approach_m', 0.06)), float(self.pk.get('lift_m', 0.127))):
                    Th = T.copy()
                    Th[:3, 3] += h * up
                    poses.append(Th)
                if all(self._ik_ok(Tp) for Tp in poses):
                    ok, how = True, (' (turned 180)' if flip else '')
                    break
            tip = (T_g @ np.r_[brush, 1.0])[:3]
            out['targets'].append(dict(name='brush', point=tip, ok=ok, how=how,
                                       dist=float(np.hypot(T_g[0, 3], T_g[1, 3]))))

        # pans: the rub approach (brush pointing down into the pan) with any of the loading rolls
        z = -up
        Rt = np.column_stack([x, np.cross(z, x), z])
        rolls = [float(r) for r in self.pk.get('load_roll_order', [-90, 0, 90, 180])]
        pans = [('pan 1', self.tray_cfg.get('blush_offset')), ('pan 2', self.tray_cfg.get('blush_offset_2'))]
        for name, off in pans:
            if off is None:
                continue
            c = (T_tray @ np.r_[np.asarray(off, float), 1.0])[:3]
            ok = False
            for roll in rolls:
                T_tip = make_T(rot=Rt, trans=c + float(self.pk.get('rub_approach_m', 0.03)) * up) \
                    @ make_T(rot=R.from_euler('z', math.radians(roll)).as_matrix())
                if self._ik_ok(T_tip @ T_wt_inv):
                    ok = True
                    break
            out['targets'].append(dict(name=name, point=c, ok=ok, how='',
                                       dist=float(np.hypot(c[0], c[1]))))
        return out

    # ---------------------------------------------------------------- drawing
    def _face(self, img, K, T_base_cam, T_cam_base, status):
        """Face box, cheek sweeps and skin tone; head distance status."""
        small = cv2.resize(img, None, fx=0.5, fy=0.5)
        lm = lg.detect_landmarks(small, self.face_mesh)
        if lm is None:
            status.append((False, 'NO FACE in view'))
            return None
        lm = np.asarray(lm) * 2.0
        dist, msg, c = None, '', None
        if self.depth is not None and self.depth_info is not None:
            T_color_depth = self.lookup(self.color.header.frame_id, self.depth.header.frame_id)
            if T_color_depth is not None:
                depth = image_to_numpy(self.depth).astype(np.float32) * 0.001
                Kd = np.array(self.depth_info.k).reshape(3, 3)
                reg = lg.register_depth(depth, Kd, K, T_color_depth, img.shape)
                z = lg.face_depth(reg, lm)
                if z:
                    c = (T_base_cam @ np.r_[lg.deproject(lm[1], z, K), 1.0])[:3]
                    dist = float(np.hypot(c[0], c[1]))
        hr = self.cfg.get('head_reach') or {}
        aim, warn = float(hr.get('aim_max_m', 0.70)), float(hr.get('warn_m', 0.72))
        close = float(hr.get('too_close_m', 0.40))
        if dist is None:
            ok, msg = True, 'face (no depth)'
        elif dist > warn:
            ok, msg = False, f'HEAD {dist:.2f} m: move {100 * (dist - aim):.0f} cm toward robot'
        elif dist < close:
            ok, msg = False, f'HEAD {dist:.2f} m: too close'
        else:
            ok, msg = True, f'head {dist:.2f} m OK'
        status.append((ok, msg))
        col = GREEN if ok else RED
        x0, y0 = lm.min(axis=0) - 20
        x1, y1 = lm.max(axis=0) + 20
        cv2.rectangle(img, (int(x0), int(y0)), (int(x1), int(y1)), col, 4)
        label(img, msg, (x0, y0 - 12), col)
        # the blush sweeps (auto look on the live landmarks; the run also shifts them toward the
        # nose and drops points near the eyes/lips, so this is the zone, within ~1 cm)
        a = self.face_cfg.get('auto_look') or {}
        look = lg.auto_look(lm, strokes_per_cheek=int(a.get('strokes_per_cheek', 2)),
                            spread=float(a.get('spread', 0.12)), start=float(a.get('start', 0.15)),
                            end=float(a.get('end', 0.70)))
        for s in look['strokes']:
            if s['product'] == 'blush':
                polyline(img, np.array(s['points']), PINK, 6)
        try:
            r = skin_tone.estimate(img, lm)
        except Exception:                                # noqa: BLE001
            r = None
        if r:
            row = y1 + 40
            for name, side in (('right_cheek', 'face right'), ('left_cheek', 'face left')):
                if name in r['per_patch']:
                    ita = r['per_patch'][name]
                    label(img, f'{side} cheek: ITA {ita:.0f} ({skin_tone.ita_class(ita)})', (x0, row), YELLOW, 0.8)
                    row += 36
        return c

    def _tags(self, img, K, status):
        # fresh = marker message stamp close to the image being drawn (not wall time: a busy
        # check tick could make good detections look old)
        fresh = False
        if self.markers is not None and self.color is not None:
            ms = self.markers.header.stamp.sec + self.markers.header.stamp.nanosec * 1e-9
            cs = self.color.header.stamp.sec + self.color.header.stamp.nanosec * 1e-9
            fresh = (cs - ms) < 2.0 or time.monotonic() - self.markers_t < 2.0
        if not fresh:
            status.append((False, 'tags 14/15 NOT seen'))
            return
        h, w = img.shape[:2]
        seen = {}
        for mid, pose in zip(self.markers.marker_ids, self.markers.poses):
            mid = int(mid)
            if mid not in TAG_SIZES:
                continue
            q, t = pose.orientation, pose.position
            T = make_T(rot=R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), trans=[t.x, t.y, t.z])
            s = TAG_SIZES[mid] / 2
            corners = np.array([[-s, -s, 0, 1], [s, -s, 0, 1], [s, s, 0, 1], [-s, s, 0, 1]]) @ T.T
            px = np.c_[K[0, 0] * corners[:, 0] / corners[:, 2] + K[0, 2],
                       K[1, 1] * corners[:, 1] / corners[:, 2] + K[1, 2]]
            inside = bool(np.all((px[:, 0] > 15) & (px[:, 0] < w - 15) & (px[:, 1] > 15) & (px[:, 1] < h - 15)))
            seen[mid] = inside
            col = GREEN if inside else RED
            cv2.polylines(img, [np.round(px).astype(np.int32)], True, col, 4, cv2.LINE_AA)
            label(img, f'tag {mid}' + ('' if inside else ' AT EDGE'), px.min(axis=0) - [0, 10], col, 0.8)
        missing = [m for m in (14, 15) if m not in seen]
        edge = [m for m in (14, 15) if seen.get(m) is False]
        if missing:
            status.append((False, 'tag ' + ' & '.join(map(str, missing)) + ' NOT seen'))
        elif edge:
            status.append((False, 'tag ' + ' & '.join(map(str, edge)) + ' at the image edge'))
        else:
            status.append((True, 'tags OK'))

    def _targets(self, img, K, T_cam_base, status):
        res = self.results
        if not res:
            status.append((False, 'checking reach...'))
            return
        if not res.get('tray'):
            status.append((False, 'no tray frame yet'))
            return
        z_table = float(res['tray_T'][2, 3])
        th = np.linspace(-math.pi, math.pi, 361)
        for r_m, col, txt in ((self.grab_reach_m, RED, f'grab limit {self.grab_reach_m:.2f} m'),):
            pts = np.c_[r_m * np.cos(th), r_m * np.sin(th), np.full_like(th, z_table)]
            px = project(K, T_cam_base, pts)
            polyline(img, px, col, 3)
            fin = px[np.all(np.isfinite(px), axis=1)]
            fin = fin[(fin[:, 0] > 0) & (fin[:, 0] < img.shape[1]) & (fin[:, 1] > 0) & (fin[:, 1] < img.shape[0])]
            if len(fin):
                label(img, txt, fin[len(fin) // 2], col, 0.7)
        h, w = img.shape[:2]
        off_row = 110
        for t in res['targets']:
            px = project(K, T_cam_base, [t['point']])[0]
            col = GREEN if t['ok'] else RED
            word = 'OK' if t['ok'] else ('TOO FAR' if t['dist'] > self.grab_reach_m - 0.01 else 'NOT REACHABLE')
            text = f"{t['name']} {t['dist']:.2f} m {word}{t['how']}"
            status.append((t['ok'], text))
            if np.all(np.isfinite(px)) and 0 <= px[0] < w and 0 <= px[1] < h:
                cv2.circle(img, tuple(np.round(px).astype(int)), 22, col, 5, cv2.LINE_AA)
                label(img, text, px + [28, 8], col, 0.8)
            else:                                        # outside the picture: list it at the side
                label(img, text + ' (out of view)', (w - 620, off_row), col, 0.8)
                off_row += 40

    def _head_band(self, img, K, T_cam_base, face_c):
        """The head distance band (0.62-0.70 m) as arcs at the face's height."""
        if face_c is None:
            return
        z = float(face_c[2])
        hr = self.cfg.get('head_reach') or {}
        aim = float(hr.get('aim_max_m', 0.70))
        th = np.linspace(-math.pi, math.pi, 361)
        for r_m in (aim - 0.08, aim):
            pts = np.c_[r_m * np.cos(th), r_m * np.sin(th), np.full_like(th, z)]
            polyline(img, project(K, T_cam_base, pts), ORANGE, 2)

    def _draw(self):
        # never let a drawing error end this node: the launch shuts EVERYTHING down (RViz too) when
        # any node exits
        try:
            self._draw_once()
        except Exception as e:                           # noqa: BLE001
            self.get_logger().warn(f'SETUP: drawing failed ({e})', throttle_duration_sec=10.0)

    def _draw_once(self):
        if self.started or self.color is None or self.color_info is None:
            return
        img = image_to_numpy(self.color)
        K = np.array(self.color_info.k).reshape(3, 3)
        T_base_cam = self.lookup(self.base_frame, self.color.header.frame_id)
        if T_base_cam is None:
            return
        T_cam_base = np.linalg.inv(T_base_cam)
        status = []
        self._tags(img, K, status)
        face_c = self._face(img, K, T_base_cam, T_cam_base, status)
        self._head_band(img, K, T_cam_base, face_c)
        self._targets(img, K, T_cam_base, status)
        bad = [m for ok, m in status if not ok]
        banner = 'READY: ' + ' | '.join(m for _, m in status) if not bad else 'FIX: ' + bad[0]
        hh = img.shape[0]  # banner at the bottom of the image (D9 23:51)
        cv2.rectangle(img, (0, hh - 70), (img.shape[1], hh), (20, 20, 20), -1)
        cv2.putText(img, banner[:110], (16, hh - 22), cv2.FONT_HERSHEY_SIMPLEX, 1.3,
                    GREEN if not bad else RED, 3, cv2.LINE_AA)
        if self.out_scale != 1.0:
            img = cv2.resize(img, None, fx=self.out_scale, fy=self.out_scale, interpolation=cv2.INTER_AREA)
        msg = Image()
        msg.header = self.color.header
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.step = 'bgr8', img.shape[1] * 3
        msg.data = img.tobytes()
        self.pub.publish(msg)
        now = time.monotonic()
        if now - self._last_status_log > 3.0:
            self._last_status_log = now
            line = ' | '.join(m for _, m in status) + (' -> READY' if not bad else ' -> FIX: ' + bad[0])
            if bad:
                self.get_logger().warn('SETUP: ' + line)
            else:
                self.get_logger().info('SETUP: ' + line)


def main(args=None):
    rclpy.init(args=args)
    node = SetupCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
