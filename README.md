# eecs106a-fa26-final

EECS 106A Fall 2026 final project: a UR7e that applies makeup (starting with blush) to a mannequin head.

Team: Shannon McFadden, Jacqueline Garcia Marin, Alicia Wang, Risha Suvarna

## Repo layout

```
ros_ws/src/
  makeup_robot/        our project package (nodes, configs, launch)
  makeup_interfaces/   our custom service (ProjectStroke)
  ros2_aruco/          ArUco detection (from lab 7, patched for per-tag sizes)
  ros2_aruco_interfaces/
labs_reference/        lab 3/5/7 code we copied from, NOT built (COLCON_IGNORE)
docs/architecture.md   how the nodes fit together + what still needs measuring
docs/mediapipe.md      MediaPipe install (pinned versions!), model download, testing
```

## Build

```bash
cd ros_ws
colcon build --symlink-install
source install/setup.bash
```

`build/`, `install/` and `log/` are in `.gitignore`. Everyone builds locally, never commit them.

**One-time MediaPipe setup:** see `docs/mediapipe.md` (pinned pip install + model download). Without it, everything still runs and uses the forehead tag.

## Run (on the lab machine)

1. Start the UR driver as in lab, and free-drive the arm to a pose where the wrist camera sees the forehead tag. The job queue records this as the "look" pose.
2. Then, depending on what you're testing:

```bash
# Sensors + RViz only (for measuring offsets, no arm motion)
ros2 launch makeup_robot makeup_bringup.launch.py run_routine:=false

# Plan both cheeks and show the strokes in RViz (/stroke_markers), never touch the face
ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true

# Full blush routine
ros2 launch makeup_robot makeup_bringup.launch.py
```

**Before the first real run**, fill in every value marked `MEASURE` in `ros_ws/src/makeup_robot/config/`. See `docs/architecture.md`.

## Git workflow

- Never commit straight to `main`. Make a branch (`perception`, `motion`, ...) and open a pull request.
- `git pull` before working at the robot, and commit + push before you leave (the lab machines are shared).
