# Debugging on the robot

**Simplest:** run things however you normally do. When something goes wrong, run

```bash
./scripts/send_logs.sh
```

from the repo folder. It sends the log of the last `ros2 launch` plus a setup check. No arguments, no prompts, the arm does not move.

## Recording a run on purpose

Instead of photos of the terminal, run the bringup through the debug script.
It saves everything to one report and pushes it to the `debug-logs` branch.

```bash
cd ~/<repo>/ros_ws
source install/setup.bash
cd ..
./scripts/debug_report.sh dry_run:=true      # same arguments as makeup_bringup.launch.py
```

- Start the UR driver in another terminal first, as usual.
- It runs for up to 120 s (`DURATION=180 ./scripts/...` for longer). Ctrl+C stops it early; the report is still saved.
- `NO_LAUNCH=1 ./scripts/debug_report.sh` only checks the setup (packages, Python versions, configs) without launching.
- `NO_PUSH=1` keeps the report local. Reports are always saved in `~/makeup_debug/`.
- On GitHub: branch `debug-logs`, newest report in `latest.txt`, all reports in `logs/`.

The report starts with a summary: the first node that died, Python tracebacks,
ERROR lines, and what job_queue / face_geometry / MoveIt said. Below that: git
state, which ROS packages are found, Python package versions (numpy, mediapipe,
opencv...), the config files, a snapshot of running nodes/topics/controllers,
and the full launch output.
