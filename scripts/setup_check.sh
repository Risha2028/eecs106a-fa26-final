#!/usr/bin/env bash
# Live setup check ALONE: camera + face / tags / tray targets drawn green or red on /setup_image.
# Nothing moves and no routine. (./scripts/demo.sh already includes it, with Enter to start.)
# RViz: Add -> By topic -> /setup_image -> Image.
exec "$(dirname "$0")/go.sh" use_aruco:=true setup_check:=true run_routine:=false "$@"
