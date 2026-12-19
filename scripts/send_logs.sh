#!/usr/bin/env bash
# After ANY run (however you started it), send its log to Claude in one step:
#   ./scripts/send_logs.sh
# Takes the log ROS saved for the most recent `ros2 launch`, adds the setup
# check (branch, packages, Python versions, configs), and pushes it to the
# debug-logs branch. Nothing launches and the arm does not move.
cd "$(dirname "$0")/.." || exit 1
LAST_RUN=1 AUTO_PUSH=1 exec ./scripts/debug_report.sh
