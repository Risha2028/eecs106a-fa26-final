#!/usr/bin/env bash
# The demo, in one command (start the UR driver in terminal 1 first):
#   ./scripts/demo.sh            # full routine: grab, load blush, force strokes, put back
#   ./scripts/demo.sh dry_run:=true    # extra arguments are passed on
#   ./scripts/demo.sh setup_check:=false   # no setup check / Enter gate: starts right away
# With the setup check (default): RViz -> /setup_image, arrange until READY, ENTER here to start.
# = go.sh (cleanup, pull, build, driver/camera checks, gripper prompt) with demo mode:
#   PREFLIGHT before anything moves + planning retries; safety stops unchanged.
exec "$(dirname "$0")/go.sh" use_aruco:=true pickup:=true force_strokes:=true demo:=true setup_check:=true "$@"
