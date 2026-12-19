#!/usr/bin/env bash
# Run ONE test and save its log automatically (use this instead of ros2 launch):
#   ./scripts/run_test.sh dry_run:=true        # dry run
#   ./scripts/run_test.sh                      # real run (in-air / contact per face_offsets.yaml)
# When the run is over (or something goes wrong), press Ctrl+C ONCE. The log
# is then pushed to the debug-logs branch by itself; Claude fills in the test
# tracker from it. Stops by itself after 30 min (DURATION=seconds to change).
# Start the UR driver in another terminal first, as usual.
cd "$(dirname "$0")/.." || exit 1
DURATION="${DURATION:-1800}" AUTO_PUSH=1 exec ./scripts/debug_report.sh "$@"
