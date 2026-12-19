# Robot makeup: a UR7e that applies blush

EECS 106A (Fall 2026) final project, UC Berkeley.

A UR7e arm with a wrist camera finds a mannequin's face, picks up a makeup brush from a tray,
loads it with blush using force control, chooses a blush shade for the skin tone it sees, and
applies it to both cheeks. Nothing is hard-coded to one station: the face and the tray are
detected each run, so the same code works when the robot, head or tray move.

Team: Shannon McFadden, Jacqueline Garcia Marin, Alicia Wang, Risha Suvarna

## How one run works

1. **Find the face.** From the start (tuck) pose, the point cloud locates the head, even when it
   is only partly in view. MediaPipe Face Landmarker then finds the cheeks and lips in a close view.
2. **Read the skin tone.** Skin patches on the cheeks and forehead are converted to CIELAB and
   scored with the Individual Typology Angle (ITA); the result picks a lighter or deeper blush.
3. **Find the tray.** ArUco tags on the side tray give the pose of the brush holder and blush pan.
4. **Pick up the brush** once for the whole run.
5. **Load blush.** The brush swirls in the pan while a force PID holds contact pressure.
6. **Apply strokes.** A fixed set of cheek strokes, planned relative to the detected face and
   tilted to its surface, with force control so the brush stays on the cheek.
7. **Return the brush** and go back to tuck.

## Design notes

- **Motion planning.** MoveIt's default RRT planner gave a different, often roundabout path every
  run, which is unsafe near a face. The planner is now a hybrid: a Cartesian straight line first,
  then a joint-space line, and RRT only as a fallback. Every path is checked for sweep, detours and
  total joint travel. Switch with `planner:=hybrid` or `planner:=rrt_only` to compare.
- **Safety.** A collision box around the head and keep-out zones near the face limit where the
  arm can go; contact moves are force-guarded.
- **No fiducials on the face.** The head is found by perception alone; ArUco tags are used only on
  the tray.

More detail: [`docs/architecture.md`](docs/architecture.md) (nodes, frames, testing order),
[`docs/look_planner.md`](docs/look_planner.md) (automatic looks and the iPad drawing app),
[`docs/troubleshooting.md`](docs/troubleshooting.md) (problems we hit and how we fixed them).

## Repo layout

```
ros_ws/src/
  makeup_robot/          project package: nodes, configs, launch, tests, iPad web app
  makeup_interfaces/     custom services (ProjectStroke, PlanLook)
  ros2_aruco/            ArUco detection (open-source package, patched for per-tag sizes)
  ros2_aruco_interfaces/
scripts/                 one-command test, demo and debug-report helpers
docs/                    architecture, looks, debugging, troubleshooting
```

## Build

Requires ROS 2 Humble, MoveIt 2 and the Universal Robots ROS 2 driver.

```bash
cd ros_ws
colcon build --symlink-install
source install/setup.bash
```

Or `source scripts/ros_env.sh` from the repo, which also works around a colcon path issue.

## Run

Start the UR driver in another terminal first.

```bash
# Sensors + RViz only, no arm motion
ros2 launch makeup_robot makeup_bringup.launch.py run_routine:=false

# Plan the strokes and show them in RViz (/stroke_markers) without touching the face
ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true

# Full demo: brush pickup, blush loading, force-controlled strokes, put back
./scripts/demo.sh
```

Before a first real run, fill in every value marked `MEASURE` in
`ros_ws/src/makeup_robot/config/` (see `docs/architecture.md`).

## Debugging

`./scripts/debug_report.sh` (same arguments as the bringup) runs the system and saves one report
with the setup check, launch output and a ROS graph snapshot to `~/makeup_debug/`.
See `docs/debugging.md`.

## Tests

Offline tests (no robot needed) for skin tone, force control, force strokes and coverage:

```bash
cd ros_ws/src/makeup_robot
python3 test/test_skin_tone.py      # likewise test_force_control.py, test_force_strokes.py, test_coverage.py
```
