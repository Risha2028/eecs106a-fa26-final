# MediaPipe face landmarks: setup and testing

The `face_landmarks` node finds the cheeks with MediaPipe Face Landmarker, so the stroke positions come from the face itself instead of hardcoded offsets.

## 1. Install (once per machine)

**Use these exact versions.** A plain `pip install mediapipe` pulls in OpenCV 5, which requires NumPy 2 and breaks ROS 2 Jazzy (built against NumPy 1.26).

```bash
pip install --user "mediapipe==1.2.3" "opencv-contrib-python==4.11.0.86" "numpy<2"
# Ubuntu 24.04 may refuse with "externally-managed-environment". If so, add:
#   --break-system-packages
python3 -c "import mediapipe, cv2, numpy; print(mediapipe.__version__, cv2.__version__, numpy.__version__)"
# expect: 1.2.3 4.11.0 1.26.x   (numpy must still start with 1.)
```

The ArUco node was updated to work with both the system OpenCV and this newer one, so tags keep working after the install.

## 2. Download the model (once per machine)

```bash
ros_ws/src/makeup_robot/scripts/download_face_model.sh
cd ros_ws && colcon build --symlink-install && source install/setup.bash
```

(The model is about 4 MB. You can commit `ros_ws/src/makeup_robot/models/face_landmarker.task` so the other machines don't need to download it.)

## 3. Check it sees the mannequin (before anything moves)

```bash
ros2 launch makeup_robot makeup_bringup.launch.py run_routine:=false
ros2 run rqt_image_view rqt_image_view /face_landmarks/debug_image
```

- **Green dots** = all 478 landmarks. **Pink** = the right-cheek stroke points, **orange** = left.
- In RViz, add TF and look for the `face_right_cheek_start` frame and the others on the cheeks.
- **"NO FACE"**: MediaPipe is trained on real faces, so a plain white styrofoam head may not register. Draw eyebrows, eyes and lips on with a marker, improve the lighting, or lower `min_detection_confidence` in `config/landmarks.yaml`.
- **Points in the wrong spot**: set `label_all: true` in `config/landmarks.yaml`, rebuild, and pick better landmark numbers from the debug image.

## 4. Choose the source

`config/face_offsets.yaml` → `cheek_source`, or override at launch with `cheek_source:=...`:

| Value | Behavior |
|---|---|
| `auto` (default) | MediaPipe if a face was seen in the last 2 s, otherwise the forehead tag. Safest for the demo. |
| `landmarks` | MediaPipe only. Refuses to plan if no face is found. |
| `tag` | Tag offsets only. The MediaPipe node isn't even started. |

The `/project_stroke` response and the face_geometry log say which source each stroke used.

## How it works

1. The color image goes to MediaPipe, which returns 478 landmarks as pixel coordinates.
2. The landmarks from `config/landmarks.yaml` are the stroke start and end points, given as `[right cheek, left cheek]`. MediaPipe's numbering is anatomical, so the camera's rotation doesn't matter.
   - **50 / 280** = upper apple of the cheek (just below the outer eye corners)
   - **116 / 345** = outer cheekbone, toward the temple
   - These were checked against MediaPipe's [canonical face model](https://github.com/google-ai-edge/mediapipe/blob/master/mediapipe/modules/face_geometry/data/canonical_face_model_uv_visualization.png). Verify them on the mannequin anyway.
3. The RealSense depth aligned to the color image gives each landmark's depth: `x = (u - cx)·z/fx`, `y = (v - cy)·z/fy`.
4. A median of the last 5 detections reduces jitter. The result is published as TF frames.
5. `face_geometry` takes those two points per cheek and does exactly what it did with the tag: fits surface normals from the point cloud, angles the brush into the face, and applies the press depth.
