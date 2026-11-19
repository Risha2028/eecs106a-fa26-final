#!/usr/bin/env python3
"""Face landmarks node: finds the cheeks with MediaPipe, no hardcoded offsets.

Inputs (RealSense, launched with align_depth.enable:=true):
    /camera/camera/color/image_raw                     color image
    /camera/camera/aligned_depth_to_color/image_raw    depth, pixel-aligned to color
    /camera/camera/color/camera_info                   intrinsics

Outputs:
    TF frames (parent = color optical frame), stamped with the image time:
        face_right_cheek_start, face_right_cheek_end,
        face_left_cheek_start,  face_left_cheek_end,  face_nose_tip
    /face_landmarks/debug_image   color image with the landmarks drawn on it

How:
  1. MediaPipe Face Landmarker finds 478 landmarks (pixel coordinates).
  2. config/landmarks.yaml says which landmarks are the stroke start/end, as
     [mannequin's right cheek, mannequin's left cheek]. MediaPipe's numbering
     is anatomical, so this holds however the wrist camera is rotated.
  3. Each landmark pixel + the aligned depth there -> a 3D point:
        x = (u - cx) * z / fx,   y = (v - cy) * z / fy
  4. Median over the last few detections to cut jitter, then publish as TF.

face_geometry looks up these frames (cheek_source: landmarks or auto) and does
the same surface-normal fitting as with the tag.

Setup (once per machine): see docs/mediapipe.md
"""
import collections
import os

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

try:
    import cv2
    import mediapipe as mp
    from mediapipe.tasks.python import BaseOptions
    from mediapipe.tasks.python import vision as mp_vision
    IMPORT_ERROR = None
except ImportError as e:   # keep the node importable so the error message is clear
    IMPORT_ERROR = e

SIDES = ('right', 'left')


# ---------------------------------------------------------------------------
# Pure helpers (no ROS) -- these are what the offline test checks
# ---------------------------------------------------------------------------
def image_to_numpy(msg):
    """sensor_msgs/Image -> numpy, without cv_bridge (avoids OpenCV version clashes)."""
    if msg.encoding in ('rgb8', 'bgr8'):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        return img if msg.encoding == 'rgb8' else img[:, :, ::-1]   # always return RGB
    if msg.encoding in ('16UC1', 'mono16'):
        img = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        return img[:, :msg.width].astype(np.float32) / 1000.0        # mm -> m
    if msg.encoding == '32FC1':
        img = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)
        return img[:, :msg.width]
    raise ValueError(f'unsupported image encoding {msg.encoding}')


def depth_at(depth_m, u, v, window, max_depth):
    """Median of valid depth readings in a (window x window) box around (u, v)."""
    h, w = depth_m.shape
    r = window // 2
    u, v = int(round(u)), int(round(v))
    if not (0 <= u < w and 0 <= v < h):
        return None
    patch = depth_m[max(v - r, 0):v + r + 1, max(u - r, 0):u + r + 1]
    valid = patch[(patch > 0.05) & (patch < max_depth)]
    return float(np.median(valid)) if valid.size else None


def deproject(u, v, z, K):
    """Pixel + depth -> 3D point in the camera optical frame."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------
class FaceLandmarks(Node):
    def __init__(self):
        super().__init__('face_landmarks')
        share = get_package_share_directory('makeup_robot')
        with open(os.path.join(share, 'config', 'landmarks.yaml'), encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)

        # If MediaPipe or the model is missing, stay alive but idle (and say so
        # loudly) instead of exiting: the bringup launch shuts EVERYTHING down
        # when any node exits, and face_geometry can still fall back to the tag.
        model = self.cfg.get('model_path') or os.path.join(share, 'models', 'face_landmarker.task')
        problem = None
        if IMPORT_ERROR is not None:
            problem = (f'Could not import MediaPipe/OpenCV ({IMPORT_ERROR}). '
                       'See docs/mediapipe.md for the pinned pip install.')
        elif not os.path.isfile(model):
            problem = (f'MediaPipe model not found at {model}. Run '
                       'ros_ws/src/makeup_robot/scripts/download_face_model.sh, then colcon build.')
        if problem:
            self.get_logger().error(f'face_landmarks DISABLED: {problem}')
            return

        options = mp_vision.FaceLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=model),
            running_mode=mp_vision.RunningMode.IMAGE,
            num_faces=1,
            min_face_detection_confidence=float(self.cfg['min_detection_confidence']),
            min_face_presence_confidence=float(self.cfg['min_presence_confidence']),
        )
        self.landmarker = mp_vision.FaceLandmarker.create_from_options(options)

        self.K = None
        self.period_ns = int(1e9 / float(self.cfg['rate_hz']))
        self.last_run_ns = 0
        n = int(self.cfg['smoothing_frames'])
        self.history = collections.defaultdict(lambda: collections.deque(maxlen=n))
        self.warned_no_face = False

        self.tf_pub = TransformBroadcaster(self)
        self.debug_pub = self.create_publisher(Image, '/face_landmarks/debug_image', 1)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self._info_cb, 1)
        color = Subscriber(self, Image, '/camera/camera/color/image_raw')
        depth = Subscriber(self, Image, '/camera/camera/aligned_depth_to_color/image_raw')
        self.sync = ApproximateTimeSynchronizer([color, depth], queue_size=5, slop=0.05)
        self.sync.registerCallback(self._images_cb)
        self.get_logger().info(f'face_landmarks ready (model {model})')

    def _info_cb(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    # ------------------------------------------------------------------
    def _images_cb(self, color_msg, depth_msg):
        now = self.get_clock().now().nanoseconds
        if self.K is None or now - self.last_run_ns < self.period_ns:
            return
        self.last_run_ns = now

        rgb = np.ascontiguousarray(image_to_numpy(color_msg))
        depth = image_to_numpy(depth_msg)
        result = self.landmarker.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))

        if not result.face_landmarks:
            if not self.warned_no_face:
                self.get_logger().warn('No face found. Check /face_landmarks/debug_image; a plain '
                                       'styrofoam head may need drawn-on eyes/brows/lips.')
                self.warned_no_face = True
            self.publish_debug(rgb, None, color_msg.header)
            return
        self.warned_no_face = False

        h, w = rgb.shape[:2]
        lms = result.face_landmarks[0]
        pix = np.array([[lm.x * w, lm.y * h] for lm in lms])

        points = {}   # frame name -> 3D point in the optical frame
        for role in ('cheek_start', 'cheek_end'):
            for side, idx in zip(SIDES, self.cfg[role]):   # [right, left]
                points[f'face_{side}_{role}'] = int(idx)
        points['face_nose_tip'] = int(self.cfg['nose_tip'])

        transforms = []
        for frame, idx in points.items():
            u, v = pix[idx]
            z = depth_at(depth, u, v, int(self.cfg['depth_window_px']),
                         float(self.cfg['max_depth_m']))
            if z is None:
                self.get_logger().warn(f'No depth at landmark {idx} ({frame}), skipping frame',
                                       throttle_duration_sec=2.0)
                return
            self.history[frame].append(deproject(u, v, z, self.K))
            p = np.median(np.array(self.history[frame]), axis=0)

            t = TransformStamped()
            t.header.stamp = color_msg.header.stamp
            t.header.frame_id = color_msg.header.frame_id   # camera_color_optical_frame
            t.child_frame_id = frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
                float(c) for c in p)
            t.transform.rotation.w = 1.0
            transforms.append(t)
        self.tf_pub.sendTransform(transforms)
        self.publish_debug(rgb, pix, color_msg.header, points)

    # ------------------------------------------------------------------
    def publish_debug(self, rgb, pix, header, named=None):
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if pix is None:
            cv2.putText(img, 'NO FACE', (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 0, 255), 4)
        else:
            for i, (u, v) in enumerate(pix):
                cv2.circle(img, (int(u), int(v)), 2, (0, 255, 0), -1)
                if self.cfg.get('label_all'):
                    cv2.putText(img, str(i), (int(u) + 2, int(v)), cv2.FONT_HERSHEY_PLAIN,
                                0.8, (0, 255, 255), 1)
            for frame, idx in (named or {}).items():
                u, v = (int(c) for c in pix[idx])
                color = (255, 80, 200) if 'right' in frame else (255, 200, 80)
                cv2.circle(img, (u, v), 8, color, 2)
                cv2.putText(img, f'{idx} {frame.replace("face_", "")}', (u + 10, v - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        out = Image()
        out.header = header
        out.height, out.width = img.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = img.tobytes()
        self.debug_pub.publish(out)


def main():
    rclpy.init()
    node = FaceLandmarks()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
