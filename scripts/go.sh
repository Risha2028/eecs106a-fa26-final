#!/usr/bin/env bash
# =============================================================================
# go.sh: ONE command for a robot test (start the UR driver in another terminal first).
#
#   ./scripts/go.sh use_aruco:=true pickup:=true dry_run:=true   # dry run
#   ./scripts/go.sh use_aruco:=true pickup:=true                 # full routine
#   ./scripts/go.sh use_aruco:=true run_routine:=false           # sensors + RViz only (aim the camera)
#   ./scripts/setup_check.sh                                     # live setup check (/setup_image), nothing moves
#
# What it does, in order:
#   1. stops anything left over from earlier runs (never the UR driver)
#   2. git pull (skipped with local changes, on an old commit, or NO_PULL=1)
#   3. colcon build + sources the workspace
#   4. checks the UR driver (/joint_states) and the camera
#   5. runs ./scripts/run_test.sh with your arguments: Ctrl+C ONCE when done,
#      the log is pushed to GitHub by itself
# Options: NO_PULL=1, NO_BUILD=1, DURATION=seconds (passed on to run_test.sh)
# =============================================================================
REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO" || exit 1
say() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
die() { printf '\n\033[31mSTOP: %s\033[0m\n' "$*"; exit 1; }

# --- 1. leftovers from earlier runs (our launch only; the UR driver is left alone)
say "1/5 Stopping leftovers from earlier runs"
PATTERNS=("makeup_robot/lib" "ros2_aruco/lib" "moveit_ros_move_group" "servo_node_main"
          "rviz2 -d /opt/ros/humble/share/ur_moveit_config" "realsense2_camera_node"
          "makeup_bringup.launch.py")
for p in "${PATTERNS[@]}"; do pkill -INT -f "$p" 2>/dev/null; done
for _ in 1 2 3 4 5 6; do
  left=0; for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && left=1; done
  [ "$left" = 0 ] && break; sleep 1
done
for p in "${PATTERNS[@]}"; do pkill -9 -f "$p" 2>/dev/null; done
echo "clean"

# --- 2. code
say "2/5 Code"
BRANCH="$(git rev-parse --abbrev-ref HEAD)"
if [ -n "${NO_PULL:-}" ]; then
  echo "NO_PULL set: not pulling"
elif [ "$BRANCH" = "HEAD" ]; then
  echo "on an old commit (detached HEAD): not pulling"
elif [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "local changes, not pulling (so nothing gets overwritten):"; git status --short --untracked-files=no
else
  git pull --ff-only -q || echo "git pull failed (no internet?): running what is here"
fi
echo "running: $BRANCH  $(git log -1 --format='%h %s')"

# --- 3. build + environment
say "3/5 Build"
if [ -z "${NO_BUILD:-}" ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  (cd ros_ws && set -o pipefail && colcon build 2>&1 | tail -n 4) \
    || die "colcon build failed: run  cd ros_ws && colcon build  to see the error"
fi
# shellcheck disable=SC1091
source "$REPO/scripts/ros_env.sh" || die "workspace not found after the build"

# --- 4. robot + camera
say "4/5 Checking the UR driver and the camera"
if ! timeout 6 ros2 topic echo /joint_states --once >/dev/null 2>&1; then
  die "no /joint_states: the UR driver is not running (or External Control stopped).
      Start the driver in terminal 1 as in lab, then run this again."
fi
echo "UR driver: OK"
if command -v rs-enumerate-devices >/dev/null 2>&1; then
  if rs-enumerate-devices -s 2>/dev/null | grep -q "RealSense"; then
    echo "camera: OK"
  else
    die "RealSense camera not found: unplug its USB cable, wait 5 s, plug it back in, run this again."
  fi
else
  echo "camera: (rs-enumerate-devices not installed, skipping the check)"
fi

# --- 5. the run
ARGS=("$@")
case " $* " in *" dry_run:=true "*) DRY=1 ;; *) DRY=0 ;; esac
case " $* " in *" pickup:=true "*|*" test:=pickup "*) GRAB=1 ;; *) GRAB=0 ;; esac
case " $* " in *" gripper_pause:="*) GRAB=0 ;; esac          # caller decided themselves
if [ "$GRAB" = 1 ] && [ "$DRY" = 0 ]; then
  say "Before the arm moves (all in this terminal)"
  echo "  1. The camera sees BOTH tray tags 14 and 15 (and the face, for the full routine)."
  echo "  2. The gripper is OPEN and EMPTY (the brush is in its holder)."
  echo "  3. Hand on the e-stop."
  while true; do
    printf '\nType  t  + Enter to open/close the gripper, or just Enter to START (Ctrl+C = cancel): '
    read -r ans || exit 1
    case "$ans" in
      t|T) ros2 service call /toggle_gripper std_srvs/srv/Trigger >/dev/null 2>&1 \
             && echo "gripper toggled" || echo "gripper toggle failed (is /toggle_gripper running?)" ;;
      "") break ;;
      *) echo "type t or just press Enter" ;;
    esac
  done
  ARGS+=("gripper_pause:=false")   # already confirmed here: the run does not pause for it
fi
# --- start gate (setup_check:=true with the routine): Enter in THIS terminal starts the arm ---
SETUP=0; ROUTINE=1
for a in "${ARGS[@]}"; do
  case "$a" in setup_check:=true) SETUP=1 ;; setup_check:=*) SETUP=0 ;;
               run_routine:=false) ROUTINE=0 ;; run_routine:=*) ROUTINE=1 ;; esac
done
if [ "$SETUP" = 1 ] && [ "$ROUTINE" = 1 ]; then
  # Background listener on the terminal: Enter -> /makeup/continue (the routine waits for it).
  # Ctrl+C still stops everything as usual.
  (
    while read -r _ < /dev/tty; do
      out=$(timeout 10 ros2 service call /makeup/continue std_srvs/srv/Trigger 2>&1)
      if printf '%s' "$out" | grep -q "success=True"; then
        printf '\n>>> START: the routine is starting (hand on the e-stop)\n\n'
        exit 0
      fi
      printf '\n>>> Not started yet (%s): wait for the "SETUP CHECK: arrange ..." line, then Enter again\n\n' \
        "$(printf '%s' "$out" | grep -o "message='[^']*'" | head -1)"
    done
  ) &
  say "SETUP CHECK: RViz -> Add -> By topic -> /setup_image -> Image"
  echo "  Move the tray / head until the banner says READY (terminal: 'SETUP: ... -> READY')."
  echo "  Then press ENTER here to start the arm. Nothing moves before that."
fi
say "5/5 Starting: run_test.sh ${ARGS[*]}"
echo "Ctrl+C ONCE when done; the log pushes itself."
exec "$REPO/scripts/run_test.sh" "${ARGS[@]}"
