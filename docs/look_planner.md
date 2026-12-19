# Looks: automatic blush, or draw your own on the iPad

Two modes (`look_mode` in `config/face_offsets.yaml`, or `look_mode:=` at launch):

- **auto** (default): no iPad needed. The robot finds the face with MediaPipe and plans a
  classic blush on its own: parallel sweeps from the apple of each cheek toward the
  cheekbone. Set the number of sweeps, their spacing and length, and whether to add a
  lipstick line in the `auto_look` block of `face_offsets.yaml`.
- **app**: the look drawn on the iPad (below). Until a look arrives it uses auto.

## Drawing on the iPad

The user draws blush and lipstick on the robot camera's own image of the mannequin.
The robot finds the face with MediaPipe (no ArUco tag), moves the drawing onto
today's face by its landmarks, turns it into 3D brush poses from the depth image,
and paints the strokes in the order they were drawn.

## Pieces

| File | What it does |
|---|---|
| `makeup_robot/look_geometry.py` | All the math, no ROS: landmark anchoring, depth registration, 3D points, surface normals, brush poses |
| `makeup_robot/face_geometry.py` | Node. Service `/plan_look` plans the current look on the latest camera frame; publishes `/stroke_markers` |
| `makeup_robot/look_server.py` | Node. Serves the iPad app on port 8080 and receives looks (`POST /look`) |
| `makeup_robot/job_queue.py` | Node. Look pose, plan, then every stroke in order (dab for blush, pause for tool changes) |
| `web/index.html` | The iPad app (built from `tools/look_planner_template.html` by `tools/build_look_planner.py`) |
| `config/reference_face.json` | The face shown on the iPad: landmarks, crop and scale (3.06 px per mm at 45 cm) |
| `config/default_look.json` | An example look in the iPad's format (classic blush + lip fill), for the offline test |
| `tools/test_look_on_bag.py` | Offline test on a recorded bag (no ROS) |

## One-time setup (inside the ros2 container)

```bash
pip install --user mediapipe
cd ~/eecs106a-fa26-final/ros_ws
colcon build --symlink-install
source install/setup.bash
```

## Test 1: perception only, with a bag (no robot, no arm)

Terminal 1, play the recording in a loop:
```bash
ros2 bag play ~/bags/pose1_front_50cm --clock --loop
```
Terminal 2, the face node:
```bash
ros2 run makeup_robot face_geometry --ros-args -p use_sim_time:=true
```
Terminal 3, ask for a plan:
```bash
ros2 service call /plan_look makeup_interfaces/srv/PlanLook
```
Expect `success: True` and "6 strokes planned" (auto mode). For the iPad look add
`-p look_mode:=app` to the face_geometry command. Open `rviz2`, set the fixed frame to
`base_link`, add MarkerArray `/stroke_markers` and the color image: pink lines on the
cheeks and lips, arrows pointing into the face.

## Test 2: the iPad

```bash
ros2 run makeup_robot look_server
hostname -I        # this computer's IP
```
On the iPad (same network) open `http://<that IP>:8080`. The send button should read
**Send to robot**. Draw, send, then call `/plan_look` again: it uses the new look.
If the iPad can't reach the computer (campus Wi-Fi often blocks this), use
**Copy look** and paste the text into `~/.ros/makeup_look.json`.

## On the robot

```bash
ros2 launch makeup_robot makeup_bringup.launch.py dry_run:=true                 # auto blush, plan + RViz only
ros2 launch makeup_robot makeup_bringup.launch.py                               # auto blush
ros2 launch makeup_robot makeup_bringup.launch.py look_mode:=app                # the iPad look
```
When the product changes, the arm goes to the look pose and waits. Swap the tool, then:
```bash
ros2 service call /makeup/continue std_srvs/srv/Trigger
```
First real runs: set `press_depth` negative in `config/face_offsets.yaml` (stops in the air).

## Offline check (what we ran on pose1_front_50cm)

```bash
python3 ros_ws/src/makeup_robot/tools/test_look_on_bag.py ~/bags/pose1_front_50cm \
  ros_ws/src/makeup_robot/config/default_look.json \
  ros_ws/src/makeup_robot/config/reference_face.json /tmp/looktest
```
Results on pose1: all 8 strokes planned with no points dropped, face at 0.452 m.
Head-motion test (image shifted, rotated up to 12 degrees, scaled 0.85 to 1.15): drawn points
landed a median 1.3 to 2.1 mm and at most 5.2 mm from where they should.

## Limits

- Plans once per run from one frame: if the head moves after planning, the strokes don't follow (yet).
- MediaPipe is trained on real faces; on the foam head its points wobble by 1 to 2 mm.
- The reference image is pose1's look pose. If the look pose changes a lot, record a new
  reference (same view as the robot) and rebuild the app with `tools/build_look_planner.py`.
- One blush shade and one lipstick shade; the app only plans placement.
