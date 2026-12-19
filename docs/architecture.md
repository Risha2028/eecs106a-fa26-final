# Makeup robot: architecture and plan

## Nodes

| Node | File | What it does | Talks to |
|---|---|---|---|
| `static_tf` | `makeup_robot/static_tf.py` | Publishes `wrist_3_link -> camera_link` (wrist RealSense) and `wrist_3_link -> brush_tip` | TF |
| `aruco_node` | `ros2_aruco` | Detects tags and publishes `ar_marker_<id>` frames. Forehead tag = **ID 12**, blush lid = **ID 13** (both 3 cm, no longer used). Tray rig: **ID 14** and **ID 15** (1.5 in) on the small side tray, neck end and forehead end; **ID 16** (1 in) flat next to the brush hole: a close-up reference for the brush holder (always visible, so not a presence check). All DICT_5X5_250 | TF |
| `face_geometry` | `makeup_robot/face_geometry.py` | Service `/project_stroke`: forehead tag + measured offsets + PCA surface normals from the point cloud give brush-tip poses. Publishes `/stroke_markers` for RViz | TF, `/camera/camera/depth/color/points` |
| `planning_scene_obstacles` | copied from lab 5 | Adds table, wall, mannequin, tripod and brush to MoveIt | MoveIt |
| `job_queue` | `makeup_robot/job_queue.py` | The routine: look, plan, dab, 5 strokes per cheek. Same pattern as lab 5 `main.py` | `/project_stroke`, MoveIt, trajectory controller |
| `tray_frame` | `makeup_robot/tray_frame.py` | Makeup tray from ArUco tags 14/15: TF `tray` (midway between the tags, x 14->15, z up) and `blush_pan` (`tray: blush_offset` in `robot.yaml`); `/tray/brush_present` from the camera: the hole next to tag 16 shows the white paper towel under the tray when the brush is out (`/tray/hole_white` = share of white pixels, for tuning). Runs with `use_aruco:=true` | `/aruco_markers`, TF |
| `coverage_monitor` | `makeup_robot/coverage_monitor.py` (+ `coverage.py`) | Closed-loop blush: `/coverage/baseline` and `/coverage/measure` measure each cheek's color gain from the camera pose. Started only when `coverage: enabled: true` in `robot.yaml` | color image, `/stroke_markers`, TF |
| (helpers) | `ik.py`, `motion.py`, `common.py` | IK, Cartesian paths, trajectory execution, force guardrail | |

## One stroke, step by step

1. Arm goes to the **look pose** and waits 1.5 s so the tag and point cloud are fresh.
2. `job_queue` calls `/project_stroke` with `side=right`. `face_geometry` returns 6 brush-tip poses and an approach pose 4 cm off the face. These are cached and reused for all strokes on that cheek.
3. **Dab**: move to `dab_above_joints`, then `dab_down_joints`, then back up.
4. Free-space move (MoveIt RRT) to the approach pose.
5. Zero the F/T sensor (brush not touching anything).
6. **Straight-line (Cartesian) path**: approach, then along the stroke 3 mm into the surface, then back off 4 cm. Runs 3x slower than planned and is **force-guarded**: if |F| > `max_contact_force`, the goal is cancelled, the brush backs straight out, and the routine stops.

## Brush pickup + loading (pickup: enabled in robot.yaml, needs use_aruco:=true)

Start with the camera seeing the tray and the face, the brush standing in its hole and the gripper open.
Steps 1 and 4 (camera brush checks) only run with `check_brush: true` (needs white paper under the hole).
After the strokes the brush is put back in its hole (`put_back_at_end`).
1. Brush check: the hole next to tag 16 must NOT look white (paper towel under the tray).
2. Pause: confirm the gripper is open (`ros2 service call /makeup/continue std_srvs/srv/Trigger`).
3. Above the handle (6 cm) -> straight down to the taught grasp (`grasp_in_frame`, relative to
   `ar_marker_16`) -> close -> lift straight up 5 in along the tray's up axis.
4. Back to the camera pose: brush check again; the hole must now look white (pickup worked).
5. Load, **force-controlled** (`pickup: force_control`, `makeup_robot/force_control.py`): from 2 cm
   above the expected powder top, 2 mm steps down until the wrist force sensor shows contact, then a
   PI controller (1 mm max steps) holds about `target_n` (3 N); 3 small circles at that depth with a PI
   correction between circles. The 8 N force guard stays on as a hard stop. Force log per run:
   `~/.ros/force_rub/*.csv` (t, phase, depth, force, step) for plots. Log lines: `FORCE RUB ...`.
6. Look at the face and do the strokes. Every `dab` (and every coverage-loop reload) re-runs step 5.

**Grab test only:** `./scripts/run_test.sh use_aruco:=true test:=pickup` grabs the brush, checks the
hole is empty, puts it back (`test_put_back`) and checks again; no face, no strokes. `RUN_SUMMARY`
has `pickup=` picked_up_and_returned | picked_up | missed | putback_missed, for success-rate stats.

Log lines: `BRUSH CHECK: ...`, `PICKUP: grasp at ...`, `PUT BACK: ...`, `LOAD BRUSH: ...`. The grasp must be taught
at the same spot on the handle as when `brush_tip_in_wrist` (0.304 m) was measured.

## Closed-loop blush (coverage)

Turned on with `coverage: enabled: true` in `config/robot.yaml` (off by default).

1. After `plan_look`, at the camera pose: **baseline** of the bare cheeks. The painted region of each
   cheek = the planned blush strokes (`/stroke_markers`) projected into the image, `brush_width_m` wide.
   The RealSense auto white balance is frozen here so colors stay comparable.
2. The planned strokes run (brush dabbed once at the start with `reload_mode: on_demand`).
3. Back to the camera pose: **measure**. `delta` = how much the cheek's CIELAB a* (pinkness) went up,
   relative to the forehead (cancels lighting), minus the baseline. `frac` = share of the cheek pinker
   than 90% of the bare cheek (bare ~0.1, covered ~1.0).
4. **Decide** (`coverage.plan_next_pass`, a proportional controller): goal = `target_delta`, raised
   so the lighter cheek comes within `even_tol` of the darker one. Extra strokes per cheek =
   remaining delta / measured gain per stroke (1..`max_extra_strokes`).
5. **Brush loading is inferred:** a pass that adds less than `min_gain_per_pass` means the brush is
   empty -> dab before the next pass. No color again after the reload -> that cheek stops
   (pan empty or brush not touching). At most `max_passes` extra passes.

Log lines: `COVERAGE baseline ...`, `COVERAGE pass N: right: delta ..., frac ... -> ...`, and in
`RUN_SUMMARY`: `dabs`, `coverage` (done | max_passes | stopped_no_color | ...), `coverage_passes`,
`coverage_right/left`. Annotated images of every measurement: `~/.ros/coverage/` on the lab PC and
the `/coverage/debug_image` topic (add an Image display in RViz).

Offline check (no robot): `python3 test/test_coverage.py` in `ros_ws/src/makeup_robot`.

## Frames

- `brush_tip` z axis = out of the gripper. Stroke poses have z pointing **into** the face and x along the stroke.
- The tag frame follows OpenCV convention: x = image right, y = image up, z = toward the camera. The mannequin's right cheek is at **negative x**.
- If TF looks wrong, run `ros2 run tf2_tools view_frames` and check that `ar_marker_12` and the point cloud frame both connect to `base_link`.

## Must measure before the first real run (search for `MEASURE` in `config/`)

| What | File | How |
|---|---|---|
| Brush tip offset | `robot.yaml` `brush_tip_in_wrist` | Ruler from the flange along the gripper axis |
| Dab joint angles | `robot.yaml` `dab_*_joints` | Free-drive there, then `ros2 topic echo /joint_states --once` (match joint **names**, the order can differ) |
| Cheek stroke start/end | `face_offsets.yaml` | Free-drive the brush tip to each point, then `ros2 run tf2_ros tf2_echo ar_marker_12 brush_tip` |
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
3. **Face landmarks** (e.g. MediaPipe on the RealSense color image + depth) replace the tag offsets, so it works on different heads/positions.
4. **More products** (lipstick, bronzer): new stroke shapes, same pipeline.

## Not built yet

- `calibration.py`: only needed if the RealSense moves to a fixed mount instead of the wrist.
- `coverage.py`: stage 2.
- Brush pick-up: stage 1 assumes the gripper is already holding the brush in its 3D-printed holder.
