#!/usr/bin/env python3
"""Rebuild web/index.html (the iPad look planner) from the template, the
reference face image and config/reference_face.json.

  python3 tools/build_look_planner.py ref_face.jpg

Run this if you record a new reference view of the mannequin: regenerate
reference_face.json + the face image first (same camera pose as the robot's
look pose), then rebuild so the iPad shows the new view.
"""
import base64
import json
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
pkg = here.parent
ref = json.loads((pkg / 'config' / 'reference_face.json').read_text())
keep = {k: ref[k] for k in ['source', 'image_size', 'crop', 'px_per_mm', 'landmarks', 'outlines']}
img = base64.b64encode(Path(sys.argv[1]).read_bytes()).decode()
html = (here / 'look_planner_template.html').read_text()
html = html.replace('__REF__', json.dumps(keep, separators=(',', ':'))).replace('__IMG__', img)
(pkg / 'web' / 'index.html').write_text(html)
print('wrote', pkg / 'web' / 'index.html')
