#!/usr/bin/env bash
# =============================================================================
# debug_report.sh: run the makeup bringup, save EVERYTHING to one report, and
# push it to the `debug-logs` branch so it can be read without photos.
#
# Usage (from anywhere inside the repo, after `source install/setup.bash`):
#   ./scripts/debug_report.sh                        # full routine
#   ./scripts/debug_report.sh dry_run:=true          # any bringup arguments work
#   ./scripts/debug_report.sh run_routine:=false
#   DURATION=180 ./scripts/debug_report.sh           # run longer (default 120 s)
#   NO_LAUNCH=1 ./scripts/debug_report.sh            # only check the setup, don't launch
#   NO_PUSH=1 ./scripts/debug_report.sh              # keep the report local
#   PUSH_FILE=~/makeup_debug/report_X.txt ./scripts/debug_report.sh  # push a saved report
#
# Press Ctrl+C any time to stop the robot run early: the report is still saved.
# Start the UR driver in another terminal first, as usual.
#
# What it collects: git branch/commit, which ROS packages are found, Python
# package versions (numpy, mediapipe, opencv...), our config files, the full
# launch output, and a snapshot of running nodes/topics/controllers.
# Nothing else from the computer. The report is saved in ~/makeup_debug/ and
# you can open it before it is pushed.
# =============================================================================
set -u

DURATION="${DURATION:-120}"
SNAP_AT="${SNAP_AT:-25}"           # seconds after launch to snapshot the ROS graph
MAX_LOG_LINES="${MAX_LOG_LINES:-20000}"

REPO="$(git rev-parse --show-toplevel 2>/dev/null)" || {
  echo "Run this from inside the repo folder."; exit 1; }
WS="$REPO/ros_ws"
STAMP="$(date +%Y-%m-%d_%H-%M-%S)"
OUT_DIR="$HOME/makeup_debug"
mkdir -p "$OUT_DIR"
REPORT="$OUT_DIR/report_$STAMP.txt"
RAW="$OUT_DIR/launch_$STAMP.raw"
SNAP="$OUT_DIR/snapshot_$STAMP.txt"
: > "$RAW"; : > "$SNAP"

strip_colors() { sed -e 's/\x1b\[[0-9;]*[A-Za-z]//g' -e 's/\r$//'; }
section() { printf '\n==================== %s ====================\n' "$1"; }
run() { printf '$ %s\n' "$*"; "$@" 2>&1; printf '\n'; }

# ----------------------------------------------------------------------------- setup checks
collect_setup() {
  section "RUN"
  echo "date:        $(date)"
  echo "launch args: ${LAUNCH_ARGS:-<none>}"
  echo "duration:    ${DURATION}s   no_launch=${NO_LAUNCH:-0}   last_run=${LAST_RUN:-0}"

  section "GIT"
  run git -C "$REPO" rev-parse --abbrev-ref HEAD
  run git -C "$REPO" log -3 --format='%h %ad %an  %s' --date=local
  run git -C "$REPO" status --short
  run git -C "$REPO" fetch -q origin
  echo "commits not pushed yet:"; git -C "$REPO" log --oneline '@{u}..HEAD' 2>&1; echo
  echo "commits on GitHub not pulled yet:"; git -C "$REPO" log --oneline 'HEAD..@{u}' 2>&1

  section "ROS ENVIRONMENT"
  echo "ROS_DISTRO=${ROS_DISTRO:-<not set: did you source ROS?>}"
  echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<not set>}"
  echo "AMENT_PREFIX_PATH:"; tr ':' '\n' <<<"${AMENT_PREFIX_PATH:-}" | sed 's/^/  /'
  echo
  echo "build folders (should only be inside ros_ws):"
  for d in "$REPO" "$WS"; do
    for b in build install log; do [ -e "$d/$b" ] && echo "  found $d/$b"; done
  done
  echo
  run bash -c "ros2 pkg list 2>&1 | grep -E 'makeup|aruco|realsense|ur_moveit|ur_robot_driver|moveit_ros_move_group'"
  echo "makeup_robot marker file:"
  ls "$WS/install/makeup_robot/share/ament_index/resource_index/packages" 2>&1 | sed 's/^/  /'
  echo "makeup_robot package.dsv / hooks:"
  cat "$WS/install/makeup_robot/share/makeup_robot/package.dsv" 2>&1 | sed 's/^/  /'
  ls "$WS/install/makeup_robot/share/makeup_robot/hook" 2>&1 | sed 's/^/  /'
  echo "install layout: $(cat "$WS/install/.colcon_install_layout" 2>&1)"
  echo "last build of makeup_robot (tail):"
  tail -n 15 "$WS/log/latest_build/makeup_robot/stdout_stderr.log" 2>&1 | sed 's/^/  /'
  echo "last build events: $(ls -l --time-style=+%H:%M "$WS/log/latest_build" 2>/dev/null | awk '{print $6}' | head -1)"

  section "PYTHON PACKAGES"
  run python3 --version
  python3 - <<'PY' 2>&1
import importlib
for name in ["numpy", "cv2", "mediapipe", "scipy", "yaml", "google.protobuf",
             "setuptools", "rclpy", "cv_bridge", "tf2_ros"]:
    try:
        m = importlib.import_module(name)
        print(f"  OK    {name:16s} {getattr(m, '__version__', '')}  ({getattr(m, '__file__', '')})")
    except Exception as e:  # noqa: BLE001
        print(f"  FAIL  {name:16s} {type(e).__name__}: {e}")
try:
    import mediapipe as mp
    mp.solutions.face_mesh.FaceMesh(static_image_mode=True, refine_landmarks=True).close()
    print("  OK    mediapipe FaceMesh can be created")
except Exception as e:  # noqa: BLE001
    print(f"  FAIL  mediapipe FaceMesh: {type(e).__name__}: {e}")
PY
  echo
  run bash -c "pip list --user 2>/dev/null | grep -i -E 'numpy|mediapipe|opencv|protobuf|setuptools|scipy|jax|matplotlib' || echo '(no matching --user packages)'"

  section "CONFIG FILES (src)"
  for f in robot.yaml face_offsets.yaml obstacles.yaml; do
    echo "----- $f"; cat "$WS/src/makeup_robot/config/$f" 2>&1
  done
  echo "----- installed copy differs from src? (stale build if yes)"
  for f in robot.yaml face_offsets.yaml obstacles.yaml; do
    cmp -s "$WS/src/makeup_robot/config/$f" "$WS/install/makeup_robot/share/makeup_robot/config/$f" \
      && echo "  same: $f" || echo "  DIFFERENT or missing: $f  (run colcon build)"
  done
  echo "----- saved iPad look (~/.ros/makeup_look.json)"
  python3 -c "import json,os;p=os.path.expanduser('~/.ros/makeup_look.json');print(f\"  {len(json.load(open(p))['strokes'])} strokes\" if os.path.exists(p) else '  none')" 2>&1
}

# ----------------------------------------------------------------------------- ROS graph snapshot
snapshot() {
  {
    echo "(taken ${SNAP_AT}s after launch)"
    run ros2 node list
    run ros2 topic list
    run ros2 service list
    run timeout 10 ros2 control list_controllers
    for t in /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw \
             /joint_states /force_torque_sensor_broadcaster/wrench; do
      printf '$ ros2 topic hz %s (5 s)\n' "$t"
      timeout 5 ros2 topic hz "$t" 2>&1 | tail -n 2; echo
    done
    run timeout 5 ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
  } > "$SNAP" 2>&1
}

push_report() {
  # Commit the report to `debug-logs` WITHOUT touching your current branch or files.
  cd "$REPO" || return 1
  NAME="logs/report_$STAMP.txt"
  PARENT=""
  git fetch -q origin debug-logs 2>/dev/null && PARENT="$(git rev-parse FETCH_HEAD)"
  TMP_INDEX="$(mktemp -u)"
  export GIT_INDEX_FILE="$TMP_INDEX"
  if [ -n "$PARENT" ]; then git read-tree "$PARENT"; else git read-tree --empty; fi
  BLOB="$(git hash-object -w "$REPORT")"
  git update-index --add --cacheinfo "100644,$BLOB,$NAME"
  git update-index --add --cacheinfo "100644,$BLOB,latest.txt"
  TREE="$(git write-tree)"
  unset GIT_INDEX_FILE; rm -f "$TMP_INDEX"
  [ -n "$(git config user.name)" ]  || export GIT_AUTHOR_NAME="makeup-debug" GIT_COMMITTER_NAME="makeup-debug"
  [ -n "$(git config user.email)" ] || export GIT_AUTHOR_EMAIL="makeup-debug@users.noreply.github.com" GIT_COMMITTER_EMAIL="makeup-debug@users.noreply.github.com"
  if [ -n "$PARENT" ]; then
    COMMIT="$(git commit-tree "$TREE" -p "$PARENT" -m "debug report $STAMP")"
  else
    COMMIT="$(git commit-tree "$TREE" -m "debug report $STAMP")"
  fi
  if git push -q origin "$COMMIT:refs/heads/debug-logs"; then
    echo "Pushed to debug-logs as $NAME. Tell Claude: \"check the latest debug log\"."
  else
    echo "Push failed. The report is still at $REPORT."
  fi
}

# Push a report that was already saved (e.g. a run where the push was skipped):
#   PUSH_FILE=~/makeup_debug/report_XXXX.txt ./scripts/debug_report.sh
if [ -n "${PUSH_FILE:-}" ]; then
  [ -f "$PUSH_FILE" ] || { echo "No such file: $PUSH_FILE"; ls -t "$OUT_DIR" | head; exit 1; }
  REPORT="$PUSH_FILE"
  STAMP="$(basename "$PUSH_FILE" .txt | sed 's/^report_//')"
  push_report
  exit $?
fi

# ----------------------------------------------------------------------------- main
LAUNCH_ARGS="$*"
echo "Collecting setup info..."
SETUP="$(collect_setup)"

STATUS="not launched (NO_LAUNCH=1)"
if [ "${LAST_RUN:-0}" = "1" ]; then
  # Use the log ROS itself saved for the most recent `ros2 launch`.
  LAST_LOG="$(ls -t "$HOME"/.ros/log/*/launch.log 2>/dev/null | head -n 1)"
  if [ -n "$LAST_LOG" ]; then
    cp "$LAST_LOG" "$RAW"
    # Nodes started with output='screen' don't write to launch.log, but each
    # node's own logger writes ~/.ros/log/<node>_<pid>_<time>.log: add those.
    for pid in $(grep -o 'process started with pid \[[0-9]*\]' "$LAST_LOG" | grep -o '[0-9]*'); do
      for f in "$HOME"/.ros/log/*_"$pid"_*.log; do
        [ -f "$f" ] || continue
        printf '\n----- node log: %s\n' "$(basename "$f")" >> "$RAW"
        sed "s/^/[$(basename "$f" | sed 's/_[0-9]*_[0-9]*\.log$//')] /" "$f" >> "$RAW"
      done
    done
    STATUS="log of the last ros2 launch: $LAST_LOG (saved $(date -r "$LAST_LOG" '+%a %H:%M:%S'))"
  else
    STATUS="LAST_RUN=1 but no ~/.ros/log/*/launch.log found"
  fi
elif [ "${NO_LAUNCH:-0}" != "1" ]; then
  echo
  echo ">>> Launching: ros2 launch makeup_robot makeup_bringup.launch.py $LAUNCH_ARGS"
  echo ">>> Runs for up to ${DURATION}s. Press Ctrl+C to stop early; the report is still saved."
  echo
  trap 'echo; echo ">>> Stopping (Ctrl+C), finishing the report..."' INT
  ( sleep "$SNAP_AT"; snapshot ) &
  SNAP_PID=$!
  timeout -s INT -k 15 "$DURATION" \
    stdbuf -oL -eL ros2 launch makeup_robot makeup_bringup.launch.py "$@" 2>&1 | tee -i "$RAW"
  STATUS="launch exited with code ${PIPESTATUS[0]} (124 = stopped after ${DURATION}s, 130 = Ctrl+C)"
  kill "$SNAP_PID" 2>/dev/null; wait "$SNAP_PID" 2>/dev/null
  trap - INT
fi

CLEAN="$(strip_colors < "$RAW" | tail -n "$MAX_LOG_LINES")"

{
  echo "MAKEUP ROBOT DEBUG REPORT  $STAMP"
  echo "$STATUS"

  section "SUMMARY (read this first)"
  echo "--- run result (for the test tracker):"
  grep -o 'RUN_SUMMARY.*' <<<"$CLEAN" | head -n 1
  grep -o 'head_dist=[0-9.]* m' <<<"$CLEAN" | tail -n 1
  grep -n 'WHY:' <<<"$CLEAN" | head -n 5
  grep -n 'ROBOT SAFETY MODE\|ROBOT PROGRAM' <<<"$CLEAN" | head -n 5
  echo
  echo "--- first processes that died / exited:"
  grep -n -E 'process has died|process has finished' <<<"$CLEAN" | head -n 8
  echo
  echo "--- Python tracebacks:"
  grep -n -A 18 'Traceback (most recent call last)' <<<"$CLEAN" | head -n 80
  echo
  echo "--- first ERROR / FATAL lines:"
  grep -n -E '\[(ERROR|FATAL)\]|Segmentation fault|exception' <<<"$CLEAN" | head -n 40
  echo
  echo "--- job_queue (the arm routine):"
  grep -n 'job_queue' <<<"$CLEAN" | head -n 60
  echo
  echo "--- face_geometry (MediaPipe + planning):"
  grep -n 'face_geometry' <<<"$CLEAN" | head -n 40
  echo
  echo "--- MoveIt planning messages:"
  grep -n -i -E 'plan(ning)? (failed|succeeded)|unable to (solve|sample)|no motion plan|collision|aborted|goal (rejected|succeeded)' <<<"$CLEAN" | head -n 30

  echo "$SETUP"

  section "ROS GRAPH SNAPSHOT"
  cat "$SNAP" 2>/dev/null || echo "(none)"

  section "FULL LAUNCH OUTPUT"
  echo "$CLEAN"
} > "$REPORT"
rm -f "$SNAP"

echo
echo "Report saved: $REPORT"
echo "  (open it with:  less $REPORT)"

[ "${NO_PUSH:-0}" = "1" ] && { echo "NO_PUSH=1: not pushing."; exit 0; }

if [ -t 0 ] && [ "${AUTO_PUSH:-0}" != "1" ]; then
  read -r -p "Push this report to the debug-logs branch on GitHub? [Y/n] " ans || ans=y
else
  ans=y
fi
case "${ans:-y}" in [nN]*) echo "Not pushed."; exit 0;; esac

push_report
