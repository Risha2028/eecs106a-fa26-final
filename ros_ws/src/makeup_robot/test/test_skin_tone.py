"""Offline check of skin_tone.py (no robot, no camera).

Paints the reference face's skin patches with known CIELAB skin colours (one per ITA class),
optionally under a tinted light, and checks the class and the white-balance correction.
Run: python3 test/test_skin_tone.py   (from ros_ws/src/makeup_robot)
"""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from makeup_robot import skin_tone as st  # noqa: E402

ref = json.load(open(os.path.join(HERE, '..', 'config', 'reference_face.json')))
L = np.array(ref['landmarks'], float)
W, H = int(L[:, 0].max() + 40), int(L[:, 1].max() + 40)

# (expected class, L*, a*, b*): typical skin values per ITA class
CASES = [('very light', 72, 9, 12), ('light', 66, 11, 16), ('intermediate', 61, 13, 16),
         ('tan', 54, 13, 19), ('brown', 44, 14, 20), ('dark', 33, 11, 15)]


def bgr_of_lab(Ls, a, b):
    px = np.array([[[Ls, a, b]]], np.float32)
    return (np.clip(cv2.cvtColor(px, cv2.COLOR_LAB2BGR)[0, 0], 0, 1) * 255).astype(np.uint8)


def face_image(skin_bgr, tint=(1.0, 1.0, 1.0), noise=6, seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), skin_bgr, np.float32)
    img += rng.normal(0, noise, img.shape)
    white = np.full((30, 30, 3), 235, np.float32)        # white paper (tag border)
    img[5:35, 5:35] = white
    img *= np.array(tint, np.float32)                     # coloured room light
    return np.clip(img, 0, 255).astype(np.uint8)


fails = 0
print('no tint:')
for want, l, a, b in CASES:
    r = st.estimate(face_image(bgr_of_lab(l, a, b)), L)
    ok = r['class'] == want
    fails += not ok
    print(f"  {'OK ' if ok else 'BAD'} want {want:12s} got {r['class']:12s} ITA {r['ita']:6.1f} -> {r['shade']}")

tint = (0.80, 0.95, 1.10)                                  # warm (yellow-orange) light, BGR gains
print('warm room light, no white reference:')
for want, l, a, b in CASES:
    r = st.estimate(face_image(bgr_of_lab(l, a, b), tint), L)
    print(f"  want {want:12s} got {r['class']:12s} ITA {r['ita']:6.1f}")
print('warm room light, white-balanced on the paper patch:')
for want, l, a, b in CASES:
    img = face_image(bgr_of_lab(l, a, b), tint)
    r = st.estimate(img, L, white_px=img[8:32, 8:32].reshape(-1, 3))
    ok = r['class'] == want and r['white_balanced']
    fails += not ok
    print(f"  {'OK ' if ok else 'BAD'} want {want:12s} got {r['class']:12s} ITA {r['ita']:6.1f} -> {r['shade']}")
print(st.describe(r))
print('FAILED' if fails else 'ALL OK', fails)
sys.exit(1 if fails else 0)
