#!/usr/bin/env bash
# Downloads MediaPipe's Face Landmarker model into makeup_robot/models/.
# Run once per machine (or commit the file), then rebuild:  cd ros_ws && colcon build
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/models"
mkdir -p "$DIR"
URL="https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/latest/face_landmarker.task"
echo "Downloading $URL"
curl -fL --retry 3 -o "$DIR/face_landmarker.task" "$URL"
ls -lh "$DIR/face_landmarker.task"
echo "Done. Now rebuild: cd ros_ws && colcon build --symlink-install"
