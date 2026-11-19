# Makeup robot: architecture and plan

## Nodes

| Node | File | What it does | Talks to |
|---|---|---|---|
| `static_tf` | `makeup_robot/static_tf.py` | Publishes `wrist_3_link -> camera_link` (wrist RealSense) and `wrist_3_link -> brush_tip` | TF |
| `aruco_node` | `ros2_aruco` | Detects tags and publishes `ar_marker_<id>` frames. Forehead tag = **ID 12**, blush lid = **ID 13** (both 3 cm) | TF |
| `face_landmarks` | `makeup_robot/face_landmarks.py` | MediaPipe finds the cheeks in the color image; aligned depth gives 3D. Publishes `face_<side>_cheek_start/_end` TF frames + `/face_landmarks/debug_image`. Setup: [mediapipe.md](mediapipe.md) | color + aligned depth images |
| `face_geometry` | `makeup_robot/face_geometry.py` | Service `/project_stroke`: cheek points (MediaPipe landmarks, or forehead tag + measured offsets as a fallback) + PCA surface normals from the point cloud give brush-tip poses. Publishes `/stroke_markers` for RViz | TF, `/camera/camera/depth/color/points` |
| `planning_scene_obstacles` | copied from lab 5 | Adds table, wall, mannequin, tripod and brush to MoveIt | MoveIt |
| `job_queue` | `makeup_robot/job_queue.py` | The routine: look, plan, dab, 5 strokes per cheek. Same pattern as lab 5 `main.py` | `/project_stroke`, MoveIt, trajectory controller |
| (helpers) | `ik.py`, `motion.py`, `common.py` | IK, Cartesian paths, trajectory execution, force guardrail | |

## One stroke, step by step

1. Arm goes to the **look pose** and waits 1.5 s so the tag and point cloud are fresh.
2. `job_queue` calls `/project_stroke` with `side=right`. `face_geometry` returns 6 brush-tip poses and an approach pose 4 cm off the face. These are cached and reused for all strokes on that cheek.
3. **Dab**: move to `dab_above_joints`, then `dab_down_joints`, then back up.
4. Free-space move (MoveIt RRT) to the approach pose.
5. Zero the F/T sensor (brush not touching anything).
6. **Straight-line (Cartesian) path**: approach, then along the stroke 3 mm into the surface, then back off 4 cm. Runs 3x slower than planned and is **force-guarded**: if |F| > `max_contact_force`, the goal is cancelled, the brush backs straight out, and the routine stops.

## Frames

- `brush_tip` z axis = out of the gripper. Stroke poses have z pointing **into** the face and x along the stroke.
- The tag frame follows OpenCV convention: x = image right, y = image up, z = toward the camera. The mannequin's right cheek is at **negative x**.
- If TF looks wrong, run `ros2 run tf2_tools view_frames` and check that `ar_marker_12` and the point cloud frame both connect to `base_link`.

## Must measure before the first real run (search for `MEASURE` in `config/`)

| What | File | How |
|---|---|---|
| Brush tip offset | `robot.yaml` `brush_tip_in_wrist` | Ruler from the flange along the gripper axis |
| Dab joint angles | `robot.yaml` `dab_*_joints` | Free-drive there, then `ros2 topic echo /joint_states --once` (match joint **names**, the order can differ) |
| Cheek stroke start/end (**tag fallback only**; MediaPipe needs none) | `face_offsets.yaml` | Free-drive the brush tip to each point, then `ros2 run tf2_ros tf2_echo ar_marker_12 brush_tip` |
| Mannequin/tripod boxes | `obstacles.yaml` | Check in RViz that the boxes cover the real objects |
| Tag sizes | `ros2_aruco/ros2_aruco/aruco_node.py` `marker_size_map` | Measure the printed black square edge to edge |

## Safe testing order

1. `run_routine:=false`: check in RViz that the tag frame sits on the forehead and the point cloud lines up with the robot model.
2. `dry_run:=true`: check that the `/stroke_markers` arrows sit on the cheeks and point into the face.
3. Set `press_depth: -0.01` (stops 1 cm **in front of** the face) and run the full routine in the air.
4. `press_depth: 0.0`, then `0.003`. Keep a hand on the e-stop.

## Stages

1. **Blush, fixed 5 strokes** (this skeleton). Target: Checkpoint 2 (11/29).
2. **Closed loop**: `coverage` node compares before/after HSV of each cheek (Logitech camera, `hsv_tuner` from lab 5) and adds strokes until even.
3. **Face landmarks**: DONE in code (`face_landmarks` node, `cheek_source: auto`). Still needs testing on the mannequin; see [mediapipe.md](mediapipe.md).
4. **More products** (lipstick, bronzer): new stroke shapes, same pipeline.

## Not built yet

- `calibration.py`: only needed if the RealSense moves to a fixed mount instead of the wrist.
- `coverage.py`: stage 2.
- Brush pick-up: stage 1 assumes the gripper is already holding the brush in its 3D-printed holder.
