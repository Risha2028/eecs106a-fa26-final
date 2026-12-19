"""Offline check of coverage.py on the real reference camera image (no ROS, no robot).

  python3 test/test_coverage.py        (from ros_ws/src/makeup_robot)

Paints fake blush onto the cheeks of tools/reference_face.jpg in steps and checks
that (1) the measured delta grows with each stroke, (2) a brightness change alone
barely moves it (forehead reference), and (3) plan_next_pass reloads the brush
when color stops going on, and finishes when both cheeks are on target and even.
Saves test/coverage_test_out.jpg with the regions drawn.
"""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from makeup_robot import coverage as cov          # noqa: E402
from makeup_robot import look_geometry as lg      # noqa: E402

ref = json.load(open(os.path.join(HERE, '..', 'config', 'reference_face.json')))
img = cv2.imread(os.path.join(HERE, '..', 'tools', 'reference_face.jpg'))
x0, y0 = ref['crop'][:2]
L = np.array(ref['landmarks']) - [x0, y0]                       # landmarks in the crop's pixels
fx, z = ref['fx'], ref['face_depth_m']
K = np.array([[fx, 0, 960 - x0], [0, fx, 540 - y0], [0, 0, 1.0]])
T = np.eye(4)                                                    # base = camera for the test

# planned strokes: the auto look on this face, lifted to 3D at the face depth
look = lg.auto_look(L, strokes_per_cheek=2, spread=0.20)
strokes = []
for st in look['strokes']:
    px = np.array(st['points'])
    strokes.append(np.column_stack([(px[:, 0] - K[0, 2]) * z / fx, (px[:, 1] - K[1, 2]) * z / fx,
                                    np.full(len(px), z)]))
masks, sides = cov.stroke_masks(strokes, T, K, img.shape, L, 0.02)
fh = cov.forehead_mask(L, img.shape)
assert sides == ['right', 'right', 'left', 'left'], sides
base = cov.region_stats(cov.to_lab(img), masks, fh)

pink = np.array([150, 110, 230], np.float32)                     # BGR blush color


def paint(im, side, alpha):
    out = im.astype(np.float32)
    m = (masks[side] > 0)[:, :, None]
    out = np.where(m, (1 - alpha) * out + alpha * pink, out)
    return np.clip(out, 0, 255).astype(np.uint8)


# 1) delta grows as blush builds up on the right cheek; left stays ~0
cur, deltas = img, []
for _ in range(4):
    cur = paint(cur, 'right', 0.12)
    st = cov.region_stats(cov.to_lab(cur), masks, fh, baseline=base)
    deltas.append(st['right']['delta'])
    assert abs(st['left']['delta']) < 0.5, st['left']
print('right delta per stroke:', ' '.join(f'{d:.2f}' for d in deltas),
      f"| frac {st['right']['frac']:.2f} (bare ~0.10)")
assert all(b > a for a, b in zip(deltas, deltas[1:])) and deltas[0] > 0.8

# 2) lighting: 20% darker image, no blush -> delta stays small
dark = np.clip(img.astype(np.float32) * 0.8, 0, 255).astype(np.uint8)
st = cov.region_stats(cov.to_lab(dark), masks, fh, baseline=base)
print(f"20% darker, no blush: delta right {st['right']['delta']:+.2f} left {st['left']['delta']:+.2f}")
assert abs(st['right']['delta']) < 1.0 and abs(st['left']['delta']) < 1.0

# 3) decision loop: simulated cheeks, brush runs dry after 4 strokes
cfg = {'target_delta': 5.0, 'even_tol': 1.5}
state, prev, load = {}, {'right': 0.0, 'left': 0.0}, 4
cur = {'right': 2.4, 'left': 1.6}                               # after the planned 2+2 strokes
strokes_last = {'right': 2, 'left': 2}
for p in range(6):
    d = cov.plan_next_pass(cur, prev, strokes_last, state, cfg)
    print(f'pass {p}: {cur} -> reload={d["reload"]} extra={d["extra"]} done={d["done"]}')
    if d['done']:
        break
    if d['reload']:
        load = 6
    prev, strokes_last = dict(cur), dict(d['extra'])
    for s, n in d['extra'].items():
        for _ in range(n):
            cur[s] += 1.2 if load > 0 else 0.1
            load -= 1
assert d['done'] and min(cur.values()) >= 5.0 - 1e-9 and abs(cur['right'] - cur['left']) <= 1.5 + 1.2

out = img.copy()
for s, m in masks.items():
    c, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(out, c, -1, (255, 0, 255), 2)
c, _ = cv2.findContours(fh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
cv2.drawContours(out, c, -1, (0, 255, 255), 2)
cv2.imwrite(os.path.join(HERE, 'coverage_test_out.jpg'), out)
print('OK')
