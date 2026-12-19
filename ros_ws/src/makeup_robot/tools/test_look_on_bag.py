#!/usr/bin/env python3
"""Offline test of look_geometry on a recorded bag (no ROS needed).

  pip install rosbags mediapipe opencv-python scipy
  python3 test_look_on_bag.py <bag_dir> <look.json> <reference_face.json> <out_dir>

1. Head-motion test: warps the camera image (shift, rotate, scale), re-runs
   MediaPipe and checks how far each drawn point lands from where the warp
   says it should be (reported in mm on the face).
2. 3D test: plans every stroke on the bag's depth data, using the robot's
   recorded joint angles and your static TF, and writes plan.json + overlay.png.
"""
import json
import sys
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from makeup_robot import look_geometry as lg  # noqa: E402


def tf_T(tr):
    q, t = tr.rotation, tr.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def read(bag):
    want = {'/camera/camera/color/image_raw', '/camera/camera/color/camera_info',
            '/camera/camera/depth/image_rect_raw', '/camera/camera/depth/camera_info',
            '/tf', '/tf_static'}
    out = {k: [] for k in want}
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in want]):
            out[c.topic].append((t, r.deserialize(raw, c.msgtype)))
    return out


def img(m):
    if m.encoding in ('16UC1', 'mono16'):
        return np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a


def chain(edges, path):
    M = np.eye(4)
    for a, b in zip(path[:-1], path[1:]):
        M = M @ edges[(a, b)]
    return M


def main(bag, look_path, ref_path, out_dir):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    look, ref = lg.load_json(look_path), lg.load_json(ref_path)
    fm = mp.solutions.face_mesh.FaceMesh(static_image_mode=True, max_num_faces=1,
                                         min_detection_confidence=0.2)
    d = read(bag)
    frames = d['/camera/camera/color/image_raw']
    t_c, cm = frames[len(frames) // 2]
    color = img(cm)
    Kc = np.array(d['/camera/camera/color/camera_info'][0][1].k).reshape(3, 3)
    Kd = np.array(d['/camera/camera/depth/camera_info'][0][1].k).reshape(3, 3)
    px_per_mm = ref['px_per_mm']

    # ---- 1. head-motion test (2D) ----
    anchor = lg.LandmarkAnchor(ref['landmarks'])
    all_pts = np.vstack([np.array(s['points']) for s in look['strokes']])
    H, W = color.shape[:2]
    report = {'motion_test': []}
    cx, cy = np.mean(ref['landmarks'], axis=0)
    for name, ang, sc, dx, dy in [('shift 60px', 0, 1.0, 60, -30), ('rotate 10 deg', 10, 1.0, 0, 0),
                                  ('rotate -12, scale 0.85', -12, 0.85, -40, 25),
                                  ('scale 1.15', 0, 1.15, 0, 0)]:
        A = cv2.getRotationMatrix2D((cx, cy), ang, sc)
        A[:, 2] += [dx, dy]
        warped = cv2.warpAffine(color, A, (W, H), borderMode=cv2.BORDER_REPLICATE)
        lms = lg.detect_landmarks(warped, fm)
        if lms is None:
            report['motion_test'].append({'case': name, 'face_found': False})
            continue
        s, b, ok = anchor.anchor(all_pts)
        got = anchor.project(s, b, ok, lms)
        truth = all_pts @ A[:, :2].T + A[:, 2]
        err_mm = np.linalg.norm(got[ok] - truth[ok], axis=1) / (px_per_mm * sc)
        report['motion_test'].append({'case': name, 'face_found': True, 'points': int(ok.sum()),
                                      'median_err_mm': round(float(np.median(err_mm)), 2),
                                      'p95_err_mm': round(float(np.percentile(err_mm, 95)), 2),
                                      'max_err_mm': round(float(err_mm.max()), 2)})

    # ---- 2. 3D plan on the bag ----
    lms = lg.detect_landmarks(color, fm)
    t_d, dm = min(d['/camera/camera/depth/image_rect_raw'], key=lambda x: abs(x[0] - t_c))
    edges = {}
    for _, m in d['/tf_static']:
        for tr in m.transforms:
            edges[(tr.header.frame_id, tr.child_frame_id)] = tf_T(tr.transform)
    for t, m in d['/tf']:
        if abs(t - t_c) < 0.2e9:
            for tr in m.transforms:
                edges[(tr.header.frame_id, tr.child_frame_id)] = tf_T(tr.transform)
    arm = ['base_link', 'base_link_inertia', 'shoulder_link', 'upper_arm_link', 'forearm_link',
           'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'camera_link']
    T_base_link = chain(edges, arm)
    T_link_color = chain(edges, ['camera_link', 'camera_color_frame', 'camera_color_optical_frame'])
    T_link_depth = chain(edges, ['camera_link', 'camera_depth_frame', 'camera_depth_optical_frame'])
    T_base_color = T_base_link @ T_link_color
    T_color_from_depth = np.linalg.inv(T_link_color) @ T_link_depth
    reg = lg.register_depth(img(dm).astype(np.float32) * 0.001, Kd, Kc, T_color_from_depth, color.shape)
    plans = lg.plan_look(look, ref, lms, reg, Kc, T_base_color)

    report['plan'] = [{'stroke': i + 1, 'product': p['product'], 'waypoints': len(p['tip_Ts']),
                       'dropped_points': p['dropped'],
                       'length_cm': round(p.get('length_m', 0) * 100, 1)} for i, p in enumerate(plans)]
    report['face_depth_m'] = round(lg.face_depth(reg, lms), 3)
    json.dump({'strokes': [{'product': p['product'],
                            'tips': [T.tolist() for T in p['tip_Ts']],
                            'approach': p['approach_T'].tolist() if p['tip_Ts'] else None,
                            'retreat': p['retreat_T'].tolist() if p['tip_Ts'] else None,
                            'surface': p['surface'].tolist(), 'normals': p['normals'].tolist()}
                           for p in plans],
               'T_base_color': T_base_color.tolist()}, open(out / 'plan.json', 'w'))

    ov = color.copy()
    for p in plans:
        col = (122, 80, 217) if p['product'] == 'blush' else (63, 23, 168)
        for T in p['tip_Ts']:
            q = np.linalg.solve(T_base_color[:3, :3], T[:3, 3] - T_base_color[:3, 3])
            u = Kc @ q
            cv2.circle(ov, (int(u[0] / u[2]), int(u[1] / u[2])), 3, col, -1)
    cv2.imwrite(str(out / 'overlay.png'), ov)
    json.dump(report, open(out / 'report.json', 'w'), indent=1)
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:5])
