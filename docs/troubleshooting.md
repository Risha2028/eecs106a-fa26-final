# Troubleshooting

Symptom -> cause -> fix. Add an entry whenever you solve something.

## "Package 'makeup_robot' not found" (after a successful colcon build)
- **Cause:** colcon sometimes leaves out makeup_robot's `ament_prefix_path` hook
  (only `pythonpath` hooks in `install/makeup_robot/share/makeup_robot/package.dsv`),
  so `install/setup.bash` never adds it to `AMENT_PREFIX_PATH`. Root cause unknown.
- **Fix:** `source scripts/ros_env.sh` instead of `source install/setup.bash`. It adds the
  missing path and prints `Ready: makeup_robot found`.
- Also check you never built in the repo root (`build/ install/ log/` next to `ros_ws`):
  delete those and open a fresh terminal.

## MediaPipe install breaks other ROS nodes
- **Cause:** a plain `pip install mediapipe` pulls in numpy 2.x (via newer OpenCV);
  ROS Humble's compiled parts need numpy 1.x.
- **Fix:** `pip install --user "numpy<2" "mediapipe==0.10.21"` (0.10.14 isn't available
  on the lab PC; 0.10.30+ may drop `mp.solutions.face_mesh`). Check with
  `NO_LAUNCH=1 ./scripts/debug_report.sh` (the report tests imports and FaceMesh).
- Run pip **inside the ROS 2 container**, or ROS won't see it.

## Old code runs (e.g. ArUco tag, no `scripts/` folder)
- **Cause:** a fresh clone starts on `main`.
- **Fix:** `git switch ipad-look-planner && git pull`, then rebuild.

## Arm swings to a strange pose during a run
- **Cause (Dec 3):** the run was not a dry run; the first move was to `dab_above_joints`,
  which were still placeholder values in `robot.yaml`.
- **Fix:** measure the dab poses (free-drive, `ros2 topic echo /joint_states --once`) or
  set `use_dab: false`. job_queue now refuses a real run while they are placeholders.
- Joint moves are now capped at 10% speed, skipped if already there, and rejected if
  the planned path is roundabout ("Rejected plan: ... roundabout path" in the log).

## "Velocity in joint N exceeding limits" (UR / controller error)
- **Likely cause:** a straight-line stroke path with a joint jump (wrist or elbow flip between
  two points), often near the edge of the arm's reach. The Cartesian path had MoveIt's jump
  check turned off.
- **Fix (Dec 5, face-tracking):** jump check on, and stroke paths are rejected before moving if a
  joint changes > 0.4 rad between 5 mm points or moves faster than 0.8 rad/s
  ("Rejected stroke path: ..." in the log). Keep the head 0.5-0.6 m from the base.
- Clear the protective stop on the pendant before running again.

## Many errors at launch, everything shuts down
- **Cause:** the bringup shuts everything down if ANY node exits; most errors you see
  ("context is invalid", rviz "rcl_shutdown() was called") are fallout.
- **Fix:** find the FIRST "process has died": run `./scripts/send_logs.sh` and read the
  summary at the top of the report.

## Arm doesn't move at all
- `run_routine:=false` never starts job_queue (sensors + RViz only).
- `dry_run:=true` with `look_joints: null` moves nowhere by design (only plans).
- Otherwise: UR driver running? External Control program started on the pendant?
  Check job_queue lines in the report ("Waiting for /plan_look", "goal rejected"...).

## Dry run says "6 strokes planned" but RViz shows no pink lines
- **Cause (fixed Dec 4):** markers were published once; a MarkerArray display added later missed them.
  face_geometry now re-sends them every second.
- Check the MarkerArray display's Topic is `/stroke_markers`; zoom in near the head.

## "Frame [base_link] does not exist" in RViz
- TF isn't published: the UR driver isn't running or the launch crashed.
- Set RViz Global Options -> Fixed Frame to `base_link`.

## iPad can't reach the lab PC
- Campus Wi-Fi often blocks device-to-device traffic: use a phone hotspot, or
  "Copy look" in the app and paste into `~/.ros/makeup_look.json`.
- The container must use host networking or map port 8080.

## "Cartesian path only 71% planned" then "could not plan the straight-line stroke"
- **Seen Dec 5** (head at 0.66 m, in-air, press_depth -0.05): the approach move worked, the stroke did not.
- MoveIt could not follow the whole straight line: a collision, an arm flip (joint jump) or out of reach.
- Since this commit the log says which, on a `WHY:` line right after the error:
  `WHY: COLLISION ... <link> <-> <object>`, `WHY: JOINT JUMP`, or `WHY: REACH`.
- Collision with `camera_mount`/`head_box`/`table`: check that box in RViz; try `tool_roll_deg`
  or raise/turn the head. Jump: try the other tool roll. Reach: move the head closer or lower.

## "Unable to sample any valid states for goal tree" then "could not plan to pose"
- **Seen Dec 5** (D5-R7, D5-R8): face found, 6 strokes planned, the move to stroke 1's approach failed.
- **Cause:** the move_group log says `Found a contact between 'forearm_link' and 'camera_mount'` and
  `Start state appears to be in collision`. The camera_mount collision box (enlarged Dec 5) overlaps the
  forearm when the wrist is folded (wrist_2 about 2.75 rad), so MoveIt thinks the arm already collides with
  itself. It then "fixed" the start by moving it 0.75 rad in its head, and the goal collided too.
- **Fix:** job_queue now refuses to start if the start pose is in collision and names the parts.
  Start from a pose where the camera bracket is away from the forearm (wrist less folded), and check in RViz
  that the camera_mount box (attached to the wrist) does not overlap the forearm. Measure the real bracket
  and shrink the box in obstacles.yaml if it is bigger than the bracket.

## IK / Cartesian / validity checks ignored the camera and gripper boxes
- **Seen Dec 5** (D5-R9): IK returned a goal where the camera box hits the forearm, and the start-pose
  check said "fine", while move_group's own planner found the collision.
- **Cause:** robot states sent to MoveIt had only joint values with `is_diff = False`, so MoveIt dropped the
  attached boxes (camera_mount, gripper, brush) for IK, Cartesian strokes and validity checks.
- **Fix:** every robot state sent from ik.py now sets `is_diff = True`.

## "Cartesian path only 74% planned" + "WHY: JOINT JUMP"
- **Seen Dec 5** (D5-R10): approach move worked (arm at the face), stroke 1 cut at 74%; with MoveIt's jump
  check off the same path was 100%.
- **Cause:** MoveIt's jump_threshold is relative (a step 5x the average), so near a wrist singularity a smooth
  but uneven path gets cut.
- **Fix:** if that happens, re-plan with MoveIt's check off and rely on our absolute `path_is_smooth`
  (max 0.4 rad per 5 mm, 0.8 rad/s as executed). A real flip is still rejected, with the joint named.

## Arm swung way up and backwards between strokes (e-stopped)
- **Seen Dec 5** (D5-R11): 3 in-air strokes done, then the move to stroke 4 (other cheek) failed twice and
  "IK attempt 3" found a different arm configuration (shoulder/elbow flipped), so the arm swung far away.
  Head was 0.97 m from the base (near the reach limit), which makes IK pick odd configurations.
- **Fix:** a move between strokes is refused if any joint would turn more than 1.5 rad
  (`MAX_MOVE_JOINT_CHANGE` in job_queue.py). Camera and gripper boxes back on. Put the head 0.5-0.65 m away.

## Moves to and between strokes are straight lines now (Dec 5)
- Random planning (RRT) to an IK answer gave roundabout paths and one arm flip (C16).
- `move_pose` now first tries a straight wrist line from where the arm is (same configuration, same path
  every run, collision-checked, path_is_smooth), slowed by `straight_move_slowdown` (8.0) in robot.yaml.
  Only if that fails does it plan freely, with the 1.5 rad joint-change limit. The log says which it used:
  "Move to pose: straight line" or "... planning freely".

## Comparing planners (hybrid vs rrt_only)
- `planner:` in robot.yaml. `hybrid` (default) = straight line first, RRT fallback; `rrt_only` = always RRT.
- RUN_SUMMARY logs planner, moves_straight, moves_rrt, move_travel (total joint travel of the moves to/between
  strokes, rad), max_move_travel (largest single move) and big_swings_refused (IK answers over the 1.5 rad limit).
- For the comparison: same head spot, same start pose, ~5 in-air runs each way.

## "OSError: [Errno 98] Address already in use" (look_server) and RViz/everything shuts down
- **Seen Dec 5** (14:23 and 14:26 runs): a previous launch was still running in the background (another
  terminal, or one suspended with Ctrl+Z), so port 8080 and the camera were taken.
- **Fix:** stop the leftovers (the UR driver is not touched):
  `pkill -f makeup_robot/lib; pkill -f moveit_ros_move_group; pkill -f "rviz2 -d /opt/ros/humble/share/ur_moveit_config"; pkill -f realsense2_camera_node`
  then check `ps aux | grep -E "look_server|move_group|rviz2|realsense" | grep -v grep` prints nothing.

## Arm plans nothing: "would turn 5.8 rad" / straight line 0% (joints wound up)
- **Seen Dec 5** (D5-R16, D5-R17): shoulder_pan 6.18 and wrist_2 6.21 rad, i.e. almost a full extra turn,
  0.1 rad from the +-2*pi limit. Every nearby pose needed them to turn further, which they can't.
- **Fix:** on the pendant (Move tab, joint angles), turn each wound joint a full turn back toward 0
  (subtract 360 deg: 354 -> -6). Clear the area and watch the camera cable. job_queue now refuses to start
  while a joint is within 0.5 rad of its limit.

## Wound-up joints: now a warning, and look_joints unwinds automatically
- The start check no longer refuses. If a joint is near +-6.28 rad it warns.
- With `look_joints` set in robot.yaml, every run starts by moving there, which unwinds wound joints.
  If that move turns any joint more than 180 deg, the routine pauses with "BIG MOVE" and waits for
  `ros2 service call /makeup/continue std_srvs/srv/Trigger` so you can clear the area first.
- The start pose's joints are printed at the start of every run ("look_joints: [...]") to copy into robot.yaml.

## "WHY: COLLISION ... forearm_link <-> wrist_3_link" on the far cheek
- **Seen Dec 5** (D5-R19): first cheek done (2/2 strokes), the far cheek's stroke folded the wrist into the forearm.
- **Cause:** each stroke fixed the tool's full orientation, including its roll about the brush axis, which
  doesn't matter for a round brush. Reaching the far cheek with that fixed roll needs the wrist folded back.
- **Fix:** for each stroke, roll angles in `free_roll_deg` (robot.yaml) are tried on paper (approach + stroke)
  and the first that plans is used; the log says "Stroke N: tool roll +90 deg".

## Straight-line move sent the arm flying up (joint travel 19.5 rad)
- **Seen Dec 5** (D5-R20): first cheek done; the move to stroke 3 (tool roll +90) was a straight TOOL line, but
  near a wrist singularity the JOINTS wound around (19.5 rad of travel). MoveIt's jump check had cut it at 79%;
  our "retry without the jump check" let it through. The arm went up and was stopped with Ctrl+C.
- **Fix:** moves to/between strokes never use the jump-check fallback. Every straight-line path (moves and
  strokes) is refused if a joint takes a roundabout route (>0.3 rad extra) or ends more than 2.0 rad
  (moves: MAX_MOVE_JOINT_CHANGE 2.0) from where it started. The tool-roll search then picks another roll.

## When a stroke can't be planned: fallbacks instead of stopping
- Per stroke, on paper, first that plans wins: tool roll (`free_roll_deg`) -> roll + small tilt about the tip
  (`tilt_deg`, 15 deg) -> the same from the camera pose (arm goes home first) -> skip the stroke.
- If a move or stroke fails to PLAN at run time (nothing moved), that stroke is skipped and the rest continue.
  Real motion errors (force limit, controller) still stop the routine.
- RUN_SUMMARY has strokes_skipped; the log says "Stroke N: tool roll .. tilt .." or "Stroke N: SKIPPED".

## Strokes skipped by over-strict path checks (tuned Dec 5, D5-R21)
- The 0.3 rad "roundabout" check on straight-line paths refused normal ones (a straight tool line makes joints
  go back and forth a little). Replaced by a total-travel limit per joint (MAX_PATH_TRAVEL 3.0 rad), which still
  catches the 19.5 rad wind-up. Net change limit 2.5 rad (a flip is ~3.1). stroke_slowdown 3 -> 4 (strokes were
  at 0.81-0.91 rad/s against the 0.8 limit).

## Root cause of most Dec 5 motion failures: working next to a wrist singularity
- Start poses had wrist_2 at 3.73, 3.27, 2.85 rad (214, 187, 163 deg): within ~35 deg of 180 deg, where
  wrist_1 and wrist_3 line up. Near it, small tool moves need big joint spins: wind-up (19.5 rad), jump-check
  cuts, joints over 0.8 rad/s, flips. The path limits only catch the symptoms.
- **Fix 1 (setup):** free-drive the camera pose with wrist 2 nearer +-90 deg (wrist bent). The routine warns
  "START POSE NEAR A SINGULARITY" when wrist 2 or the elbow is within ~25 deg of 0/180.
- **Fix 2 (planner):** every stroke option (roll, tilt, from the camera pose) is scored by its singularity
  margin along the move + stroke (smallest |sin| of wrist 2 / elbow), and the best is used, not the first.
  The log shows "singularity margin 0.xx" (1 = far, 0 = singular).

## AUTO AIM (Dec 5): the robot picks its own camera pose
- Start with the camera roughly on the face. After the first look, job_queue computes a camera pose
  `view_distance` (0.40 m) straight in front of the face, image upright, tries IK from several seeds, keeps the
  configuration with the best singularity margin (no wound joints, collision-free), moves there (free planning,
  collision-checked; >180 deg joint turn pauses with BIG MOVE), looks again and plans the strokes from there.
- Log: "AUTO AIM: moving the camera ... (singularity margin 0.29 -> 0.9x ...)" or "already good; staying".
- Turn off with `auto_aim: false` in robot.yaml.

## Stroke skipped by joint limits, not the computer box (D5-R23)
- 3/4 strokes done, stroke 3 skipped. No collision was reported (the computer box was not involved). Every
  option for stroke 3 was refused by the joint limits: wrist_3 turning 2.6-2.85 rad (limit 2.5), or shoulder_pan
  winding 3.8-10 rad (real wind-up).
- wrist_3 only spins the tool about its axis, so it now gets 1 rad more room in all limits (ik.WRIST3_EXTRA).
- Auto-aim reached only margin 0.43: the head is low (box centre 0.15 m above the base) and off to the side.

## Physical sweep check replaces the per-joint caps (Dec 5)
- Removed: 1.5/2.0/2.5 rad joint-change limits, 3 rad travel limit, the wrist_3 exception, the RRT
  "roundabout" joint check. They measured joint angles, which can't tell a harmless tool spin from an arm swing.
- Now every planned path (straight-line and free) is checked with forward kinematics (/compute_fk, 15 points):
  no arm part (elbow, wrist 1-3, camera) may travel more than SWEEP_ALLOWANCE (0.40 m, ik.py) farther than the
  brush tip. Log: "Rejected path: the elbow would sweep 1.20 m while the brush tip moves 0.05 m ...".
- Kept: path_is_smooth (per-step jump / joint speed vs the controller), BIG MOVE pause (>180 deg asks first),
  force limit, collision checking.

## Robot stopped by itself mid-move ("execution finished (error_code=-1)")
- **Seen Dec 5** (D5-R24): 17 s into a free move to stroke 4 the controller aborted; our log had no reason.
- The run log now records the robot's safety mode and whether the External Control program is running
  (`ROBOT SAFETY MODE: PROTECTIVE_STOP`, `ROBOT PROGRAM STOPPED`), also in the report summary.
- PROTECTIVE_STOP = the arm bumped something or hit a joint limit: look for contact (head stand, table, cable),
  clear it on the robot screen, restart External Control. PROGRAM STOPPED = External Control stopped; restart it.

## Face-up layout (head lying on its back on the table), added Dec 5
- Why: with the head upright 0.9 m away, the far cheek kept being skipped (wrist singularity, C19).
  Face-up, the brush points straight down, the UR's best-behaved pose, and both cheeks are alike.
- Code: the head box follows the head (chin -> forehead decides upright vs lying), and AUTO AIM
  puts the camera 0.40 m above a face that looks up, keeping the image turned as it was when
  the face was found. Upright behaviour is unchanged (checked: same box as before).
- Log lines to look for: `AUTO AIM: face is looking up (head lying down)`, and a head box whose
  centre z is below the nose.

## "MediaPipe found no face" with the head lying face-up
- **Seen Dec 5 18:59:** MediaPipe only finds roughly upright faces; a head lying on the table looks
  sideways or upside down to the camera.
- **Fix (code):** `detect_landmarks` now retries with the image turned 90/180/270 deg and turns the
  landmarks back. The log says `Face found with the image turned N deg` when that was needed.

## "MediaPipe found no face" on the SECOND look (after AUTO AIM), brush on
- **Seen Dec 5 21:13:** the first look found the face; AUTO AIM moved 13 deg for no real gain
  (margin 0.99 -> 0.98); from 0.40 m above, with the 30 cm brush hanging in the camera's view,
  the face was not found and the routine stopped.
- **Fix (code):** AUTO AIM only moves for a clearly better arm pose (margin +0.1). If a later look
  fails, the strokes from the last good look are used (the head does not move); the run carries on.

## Brush dragged over the forehead/nose going from one cheek to the other
- **Seen Dec 5 21:27** (first touch run, press_depth 0.0, approach 0.04): the move between strokes was
  one straight line 4 cm off the face, which passes through the nose and forehead. The bristles
  are not in the collision model and the head box sits behind the face, so the planner can't see it.
- **Fix (code):** moves between strokes lift the brush straight off the face (`travel_lift`, 10 cm,
  then 5 cm), go across, and come straight down. Log: `Move to pose: straight line (lifted 10 cm off the face)`.

## Arm flies up in the air on the way to a stroke (free / RRT move)
- **Seen Dec 7 17:23** (head lying face up, head_dist 0.76 m): strokes 1-2 fine; for stroke 3 no
  straight-line path planned (77-86%, near the reach limit), so the move fell back to free planning
  (RRT): `Move (rrt): joint travel 11.49 rad` (normal moves: 2-6 rad). The arm went up and around;
  e-stopped. **Dec 5 21:36 was the same:** interrupted right after the run's only RRT move.
- **Cause:** the sweep check compares each arm part's travel with the brush tip's. When the whole
  tool flies up and around, the tip travels far too, so the check passed.
- **Fix (code):** free (RRT) paths are also rejected if the brush tip would travel more than
  1.5x the direct distance + 15 cm (`DETOUR_FACTOR`, `DETOUR_ALLOWANCE` in `ik.py`). The next IK
  answer is tried, then that stroke is skipped. Log: `Rejected path: the brush tip would travel ...`.
- **Setup:** put the head closer to the robot (head_dist ~0.65-0.70 m, as in the good Dec 5 runs).
  At 0.76 m the arm is near full reach, straight lines fail, and the fallback gets used.

## Grab test: closed on the brush, then stopped ("could not plan a straight-line move at the tray")
- **Seen Dec 8 02:08** (`test:=pickup`): the approach and the move down were right, the gripper
  closed on the handle, then the 5 in lift only planned 73%: `WHY: REACH`. The brush was
  **0.86 m** from the robot base, at the edge of the UR7e's reach; lifting goes further out.
- **Fix (setup):** put the tray (and head) closer to the robot, about 0.5-0.65 m from the base.
- **Fix (code):** the whole grab (down + lift) is now planned before the arm moves; if it does not
  fit, the run stops with "out of the arm's reach (brush X m from the robot base)" and nothing moves.
  The dry run (`dry_run:=true`) shows the same check as `whole grab (down + lift) plans OK`.
- **Recovery if it happens:** `ros2 service call /toggle_gripper std_srvs/srv/Trigger` to open the
  gripper, then free-drive the arm up and away from the tray.

## Run stops: "could not plan to joint configuration" / "Rejected path ... roundabout"
- **Seen Dec 8** several times (moves to/from the tray and back to the look pose): MoveIt's free
  planner (RRT) is random; some tries come back as big loops, which the detour check refuses.
- **Fix:** moves away from the face now use a deterministic **joint-space line** first (like the
  UR's MoveJ: every joint goes straight from start to goal, smooth start/stop, peak 0.6 rad/s),
  collision-checked at 30 poses along the way plus the sweep check. Same start and goal always
  give the same path. RRT (4 tries) only if something blocks that line. Log: `Move (joint)`,
  `RUN_SUMMARY ... moves_joint=`. If the line is blocked, the log says by what.

### Stroke planning takes minutes / arm swings around near the face before a stroke (D8 06:08)
- **Symptom:** long pauses (up to minutes) before a stroke; or before stroke 3 the log showed
  `tool roll +180 deg` then `Move (joint): joint travel 11.02 rad` and the arm wound around next
  to the head (e-stopped).
- **Cause:** the stroke search tried up to 40 roll/tilt options and ran RRT (up to ~5 s) for each
  one whose straight approach failed, often for options whose stroke could not plan anyway. The
  180 deg tool flip needed a wrist re-wind, and the joint-line fallback allowed it because no
  single joint passed the 180 deg BIG MOVE limit (the travel was spread over several joints).
- **Fix:** `fast_stroke_search` (robot.yaml): options are compared with straight and joint-line
  paths only, the stroke is checked before the approach path, the last stroke's roll/tilt is tried
  first, the search stops after `stroke_search_time_s`, and RRT runs only for the first two options
  if nothing else works. `near_face_max_travel_rad: 4.0` refuses any free move near the face whose
  joints turn more than 4 rad in total; next option -> camera pose -> skip that stroke. Log lines:
  `Stroke N: search took X s`, `... arm configurations refused`. `fast_stroke_search: false` = old search.

### Blush lands on the lips
- **Cause:** `auto_look` started each sweep 15% before the cheek apple (toward the mouth) and the
  lower sweep sat 20% of the stroke length lower; a slightly-off face fit then reached the lips.
- **Fix:** `start: 0.1`, `spread: 0.12` (26 mm from the lips on the reference face, was 19), plus
  `keep_out_mm: 15` (face_offsets.yaml): blush points within 15 mm of the lips or eyes are dropped
  and a cut stroke keeps its longest piece (never jumps across). Also protects iPad drawings.

## Grab refused: "could not plan the whole grab from the start pose (brush 0.7x m from the robot base)"
- **Seen Dec 8 20:59 and 21:34** with the tray well within reach (0.71-0.74 m); 21:08 from the same
  tuck grabbed fine. Intermittent.
- **Cause:** 0ff4e10 (Dec 8 15:52) added `near_face_max_travel_rad: 4.0` to refuse free moves that
  turn the joints > 4 rad near the face, but the check before the grab (`stroke_plans`) applied it
  to the tray too. Unfolding from the tuck to the tray takes ~4-5 rad (Dec 8: 4.77, 4.25, 4.27,
  3.98, 3.88 rad), so it passed only when the random planner found a path just under 4.0.
- **Fix:** the tray checks (grab, blush loading, pickup preview) pass `near_face=False`;
  strokes keep the 4 rad cap. Collision, sweep and detour checks still apply to every free move.

## Put back: the hanging brush nearly hits the other brush holder
- **Seen Dec 8 evening** (team): on the way back to the hole the brush swung toward the other holder.
- **Cause:** the tray and the holders are not in the MoveIt planning scene, and put back made one
  free move (~3.8 rad) straight to the lift pose (bristles just above holder height), so the path
  could carry the brush sideways at holder height.
- **Fix:** put back first goes to `pickup: putback_clear_m` (10 cm) above the lift pose, then straight
  down (log: `PUT BACK: coming in from 10 cm above`). If that point is out of reach it warns and uses
  the old move. Proper fix later: add the tray rig as a collision box placed from tags 14/15.

## Grab refused: "Rejected path: the brush tip would travel 4.5 m ... a roundabout free path"
- **Seen Dec 8 21:43** (pickup dry run), after the 4 rad fix. Tray at 0.71 m, same tuck as 21:08 (grabbed).
- **Cause:** from the tuck the straight line to the tray only plans ~86% and the joint-space line is
  blocked (`computer <-> camera_mount`), so the free path is random (RRT). The pre-grab check
  (`stroke_plans`) tried ONE RRT path; when it came back as a loop the detour check (rightly) refused
  it and the whole grab was refused. `tool_move` itself already tried 4.
- **Fix:** at the tray (`near_face=False`) the check tries up to 4 IK answers / RRT paths (log:
  `Tray move checked OK on try N/4`), and `tool_move` tries 8. Loops are still refused.
- **Also check:** is the `computer` box in `config/obstacles.yaml` really where this lab's computer is?
  If it's from another station it blocks the direct path for nothing.

## Demo run stops after the blush: "could not plan to joint configuration (20 tries ...)"
- **Seen Dec 8 21:55** (demo mode): preflight OK, grab OK, blush loading OK, then the move from the
  pan back to the tuck failed 20x. Joint line blocked (`computer <-> camera_mount`), RRT paths loops.
- **Fix (code, demo mode):** a joint move that won't plan first lifts the wrist 10 cm straight up,
  then tries again once (log: `DEMO: ... lifting 10 cm straight up`).
- **Fix (setup, better):** don't start from the folded tuck. Start from a pose above the table
  between the tray and the head (camera ~40-50 cm up, both tags + face in view, wrist not folded).
  Moves to/from the tray get much shorter (21:55 the tuck -> tray move was 8.8 rad).
- **Check:** is the `computer` box (config/obstacles.yaml, center [0.10, 1.0, 0.02]) where a real
  computer is at this station? If not, it blocks the direct path for nothing.

## Strokes all skipped: "N arm configurations refused (more than 4.0 rad of joint travel near the face)"
- **Seen Dec 9 00:38** (demo, start at the tuck): grab + blush OK, both strokes skipped, then the
  robot went back to the tray to put the brush away (looked like "going the wrong way").
- **Cause:** the 4 rad near-face cap (0ff4e10, against the D8 06:08 11 rad swing next to the head)
  also applied to the first move from the camera pose (the tuck) to the face, and unfolding from
  the tuck takes ~4-5 rad. Pass/fail depended on which IK answer came up.
- **Fix:** moves that START at the camera pose use `from_camera_max_travel_rad` (6.5); moves
  starting anywhere else (next to the head, between strokes) keep `near_face_max_travel_rad` (4.0).

## Blush on the eye (D9 01:00)
- **Cause:** the plan kept 15 mm from the eyes, but the brush is ~25 mm wide and its bristle tip is
  ~2 cm off the gripper axis (same brush: cheek found at +23 mm with tool roll +90, +4 mm with roll 0;
  D8 21:08 the roll-0 cheek hovered 1 in away). Rotated sideways, that offset moves the stroke ~2 cm.
- **Fix now:** `keep_out_mm: 30` in face_offsets.yaml. **Real fix:** measure the tip (touch one point
  with 4 wrist rotations, solve for the tip offset) and set `brush_tip_in_wrist` to [dx, dy, dz].

## Camera/wrist hit the robot's own arm during a stroke (D9 01:00, right cheek)
- **Cause:** the `camera_mount` collision box (obstacles.yaml) was shrunk to 0.10 x 0.135 x 0.07 because
  the bigger one collided at the tuck (C15); the real camera + bracket + USB cable is bigger, so the
  planner allowed a wrist pose where they touch. The F/T saw it: stroke 3 stayed at 3.4-4.0 N while
  backing off 3.7 mm (a cheek would have let go).
- **Fix now (force-strokes):** force stroke stops + backs off when F stays > self_contact_n for 3
  readings while backing off. **Real fix:** measure the camera + bracket + cable and model them.

## Brush length was 3.3 cm too long (pivot calibration, D9 01:50)
- **How measured:** the robot grabbed the brush from the tray (`test:=pickup`, Ctrl+C after the lift);
  bristle tip held on the center of tag 15 in freedrive with the wrist rotated 0 / +83 / -99 deg and
  tilted 19 deg; `tf2_echo base_link wrist_3_link` at each; least squares for the tip in wrist_3_link
  and the touched point. Result [0.7, -3.4, 301.3] mm, every pose within 3-5 mm. Tape: 30.5 cm.
- **Was:** 0.3345 (from tray geometry). Every "2 cm short" and "+23..+33 mm past the camera surface"
  so far was mostly this. press_depth +0.02 and the 2 cm rub start were compensating it.
- **Changed with it (branch `brush-length`):** brush_tip_in_wrist 0.301; force rub start_above_m
  0.02 -> 0.035; force_strokes start_before_m 0.005 -> 0.015; blush press_depth 0.02 -> -0.005;
  brush_handle box ends where the bristles start (0.265).
- **Not off-axis:** rotating the wrist 178 deg moved it 0 mm, so the tip is centred for this grab. The
  earlier "2 cm off-axis" idea was wrong; the eye / pan / cheek-to-cheek differences come from elsewhere
  (grab repeatability, the camera seeing each cheek at a different angle).
- **Redo it** if the brush, the gripper fingers or the grasp height change.

## Rub circles on the edge of the blush pan (D9 01:11, 01:56)
- **Cause:** `tray.blush_offset` was hand-tuned on Dec 8 while the brush length was 3.3 cm wrong;
  touching the powder centre with the calibrated brush showed it 2.6 cm off (x 1.3, y 2.2 cm) and
  1.7 cm too low.
- **Fix:** touched value [-0.012, -0.067, 0.023]: brush in the gripper, tip on the middle of the
  powder, tags in view (`run_routine:=false`), `ros2 run tf2_ros tf2_echo tray brush_tip`.
  Redo whenever the pan or the tags move on the tray.

## Run stops after the blush: can't plan the way back to the tuck (D8 21:55, D9 01:56, ...)
- **Cause:** the tuck is folded the opposite way from every working pose (base ~216 deg away, elbow and
  wrist flipped), and next to the (real) computer the joint-space path back is blocked; RRT returns loops.
- **Fix (`look_once: true`, robot.yaml):** the face is planned at the start pose BEFORE the grab;
  then grab -> load -> strokes -> put back with no return to the start pose in between. The final
  return is optional (the run ends "done" if it can't be planned). The "from the camera pose" stroke
  fallback is off in this mode (it would go back to the tuck). The 4 rad near-face cap only applies
  when the brush starts within 25 cm of the face (from the pan / tuck: 6.5 rad).
- **Requires:** the head does not move after the start. `look_once: false` = old order.

## Brush crashed into the face, force limit + protective stop (D9 02:12, stroke 3)
- **What the log shows:** move to stroke 3 = a STRAIGHT move turning the joints 5.6 rad next to the head
  (the 4 rad cap only checked free moves); stroke 3 ran at singularity margin 0.03 (search timed out
  and used its best option); force search touched on its first reading (every stroke did: the face is
  >= 1.5 cm closer than the camera surface since the brush length fix) -> 5.2 N -> 8.1 N -> stop.
- **Fixes:** straight moves near the face are capped like free moves (refused -> capped free plan);
  stroke options below `min_stroke_margin` (0.15) are refused (none left -> skip the stroke); force
  strokes start 3 cm out and must see air first (touching on the first reading -> start 8 mm further
  out); mid-stroke force > `backoff_n` (3 N) -> the rest of the stroke 4 mm further out.
- **After a protective stop:** `ros2 service call /dashboard_client/unlock_protective_stop std_srvs/srv/Trigger`,
  then restart External Control / the driver as in lab.

## Brush dragged over the nose between cheeks; protective stop mid-stroke (D9 02:25)
- **Drag:** the one-piece lifted move (up 10/5 cm, across, down) didn't plan for stroke 3, so it fell
  back to a direct straight line at stroke height across the nose. **Fix:** near the face, if the
  one-piece lift fails, the move is split into 3 jobs (straight up off the face -> across above it ->
  straight down); if a piece can't be planned the stroke is skipped, never a direct line.
- **Protective stop:** mid-stroke 4 at only 1.2-1.6 N on the face; just before, shoulder_lift was -3.76
  (upper arm swung back/down, elbow low by the table/tray, which is not in the planning scene).
  **Fix:** near the face, IK answers / straight paths ending outside `stroke_shoulder_lift_range`
  [-2.9, -0.2] are refused.
- **Bug fixed:** skip_stroke didn't drop a pending `force_stroke`, so a force stroke could start from
  the wrong place after its approach failed to plan.

## Every stroke "SKIPPED, no way to reach it found" right after the blush (D9 03:00, 03:08)
- Looked like the robot was stuck (each stroke searches 10-20 s first). Not the TF warnings
  ("Unable to transform object from frame 'ar_marker_14'" is MoveIt noise, ~2500 per run in good runs too).
- **Cause:** with look_once the strokes start from the blush pan, and the pan's tool roll decides the wrist
  winding. 02:37/02:47 loaded at roll -90 -> strokes done; 03:00 (+90) and 03:08 (0) -> nothing reachable.
  The roll was picked by best margin, which changes run to run. (Also 24b90a9 had cut tilt to 8 deg:
  every good run used 15; restored as a last resort in 233b509.)
- **Fix:** `pickup.load_roll_order: [-90, 0, 90, 180]`: first roll with margin >= 0.5 wins; RRT fallback
  for 6 stroke options (was 2) before skipping.

## "Backflip" on the first move (tuck -> above the brush)
- **Seen** in most D9 runs: that move turned the joints 8.9-9.0 rad (base spin + elbow and wrist flip).
  D9 03:00 the same move was 3.88 rad: tool_move took the FIRST free path that worked.
- **Fix:** tray moves (tool_move) compare up to `shortest_of` (6) paths and take the shortest, stopping
  early at `short_enough_travel_rad` (4.5). Log: `Free move: shortest of N paths, X rad (others: ...)`.
- **Real fix:** a start pose in the working fold (the tuck is folded the opposite way; see above).

## Put back went into the blush pan and knocked it over (D9 03:33)
- **Cause:** the rig was moved by hand mid-run (the robot looked stuck: it was really searching ~25 s
  each for strokes 1-2, arm still). The tray position is LOCKED at the start, so put back aimed at
  where the hole used to be. Never move the tray/rig during a run.
- **Fix:** before lowering into the hole, from above it, `tray_recheck` compares live tags 14/15 with
  the lock; moved > `putback_moved_tol_m` (2.5 cm) -> stop, don't lower (take the brush out by hand).
  Stroke searches now log "searching for a way to reach it (... the arm holds still)".
- **Only the left cheek** that run: the tray sat at (0.24, 0.72) instead of (0.34, 0.67) where the good
  runs had it; from that pan pose the right cheek was unreachable. Keep the tray taped at (0.34, 0.67)
  (`ros2 run tf2_ros tf2_echo base_link tray`).

## Right cheek unreachable after the blush / long stalls in the stroke search (D9 03:44)
- **Why it's hard:** the head is ~0.78 m from the robot base (log: head_dist) and the brush must point
  down at the cheek, so the wrist sits ~30 cm above it: the arm is nearly straight (UR7e reach ~0.85 m),
  close to an elbow singularity, and only a 15 deg tilt reaches. Moving the head ~8-10 cm closer to the
  base (head_dist ~0.68-0.70) makes the strokes reachable upright and the searches short.
- **Why it got worse:** tilt_deg [0, 8, -8, 15, -15] sorted by tilt put every 15 deg option after the
  20 s search budget; they were never tried. Back to [0, 15, -15] (upright still preferred).
- **Order:** `nearest_cheek_first`: strokes nearer the blush pan go first; the far cheek is reached from
  the near one; still unreachable -> retried after the others (`retry_skipped_strokes`).
- **Head distance check (`head_reach` in robot.yaml):** after the face is planned the log prints
  `head distance OK (0.68 m)` or `HEAD TOO FAR: ... Move the head ~8 cm toward the robot base`.
  Every unreachable stroke repeats the hint. Demo pre-flight stops before moving only past 0.82 m.
  `RUN_SUMMARY` has `head_dist=`.
- **Over-the-cheek retry (`over_face_retry`):** a stroke still unreachable after the other cheek ->
  camera moved over that cheek (AUTO AIM pose, view_distance), face found again, stroke re-planned
  and tried once more; then skipped. A failed move there skips only that stroke. Doesn't help if the
  cheek itself is out of reach (HEAD TOO FAR / OUT OF REACH line): move the head instead.

## Grab "could not plan the whole grab from the start pose" right after moving the head closer (D9 04:12)
- **Symptom:** PREFLIGHT OK, then ROUTINE STOPPED before moving; joint line blocked computer <->
  camera_mount, every free path "roundabout" (0.62-0.70 m vs 0.61 allowed).
- **Cause:** the head moved to 0.65 m (nearer the tray side) and its collision box sits in the way of
  the tuck -> tray paths. The pre-flight checked the grab BEFORE the head box was placed, so it passed.
- **Fix:** pre-flight now checks face -> grab -> force (head box in place first). Demo: no grab plan
  from the start pose -> lift 15 cm straight up and plan again. Setup: keep the head 0.62-0.70 m from
  the base but a little sideways, away from the tray.

## Brush touched the lips going cheek -> cheek (D9 04:28)
- **Cause:** the lifted path was planned but refused by the near-face travel cap (5.1 rad > 4.0); the
  fallback then free-planned a joint move straight to the other cheek's start: no lift at all.
- **Fix:** a refused lifted path now goes up / across / down as separate moves (never straight to the
  stroke start near the face); the move across must keep the brush within 4 cm of its height
  (`across_max_drop_m`), else another path, else that stroke is skipped. travel_lift [0.20, 0.15, 0.10].

### Pan rub stuck: "FORCE RUB search: F 5.7 N ... depth 0.0 mm, step -2.0 mm" over and over (D10 00:07)
- **Symptom:** at the blush pan, the same search line repeats every 0.4 s with ~5.7 N and depth 0.0 mm;
  the arm doesn't move. The run was stopped (controller dropped) while it was stuck.
- **Cause:** the force reading was already above target at the START point (1.5 cm above the powder).
  The PI wants to back off, but depth can't go above the start, so the same pose was re-sent forever.
  Same sensor drift as the force-stroke drift (D9 21:15), not the powder.
- **Fix:** after 3 such readings at depth 0: lift 2 cm (guarded, 8 N stop on), re-zero, restart the rub
  once; if it happens again, skip that loading (demo) or stop. Log: `FORCE RUB: ... sensor drift`.
  If you see it often, check the camera/gripper cables for tension at the pan pose.

### Phantom 4-6 N force right after long arm moves (D10 00:04, run 2026-12-09_23-54-15)
- **Symptom:** stroke 3 "force stayed 4.2 N although the brush moved out" -> skipped even after re-zeroing;
  pan 2 rub read 5.7-6.1 N at the start point (1.5 cm above the powder). Short moves before (pan 1, stroke 4)
  were fine.
- **Cause:** the sensor was zeroed 50 ms after the arm stopped from long fast moves (3.9 rad before
  stroke 3, 7.2 rad before pan 2), while the reading was still settling.
- **Fix:** every zero now waits `ft_zero_settle_s` (1.5 s) after the move, zeroes, then waits
  `ft_zero_after_s` (0.3 s) before the next move (robot.yaml). Adds ~2 s per zero.
- **Still open:** the move to pan 2 turned the joints 7.2 rad (roll -90 at the pan after roll 0 on the
  cheek; 32 s). If it recurs, prefer the pan roll closest to the current wrist.

### First stroke skipped: 5.5 N "touching" while backing 6 cm away, right after a re-zero (D10 00:23, run 2026-12-10_00-19-13)
- **Symptom:** stroke 3 found the cheek (1.2 N), hit 4.35 N in piece 1, "not the cheek" -> 25 mm out,
  re-zeroed, then read 5.9 -> 5.5 N while backing off 8 mm x 8 (7 cm) -> skipped. Rest of the run fine
  (`result=done`, 3/4 strokes, both pans, brush returned).
- **Cause (not certain):** that zero did not hold. Either the driver did not apply it (its answer was
  never checked) or it was taken while something still loaded the brush. Force is |F|, so a zero taken
  under ~5 N shows as ~5 N in free air.
- **Change:** every zero now logs `F/T ZERO: <before> -> <after> (<driver answer>)`; if the reading
  right after is above `ft_zero_check_n` (1 N) it zeroes again (up to 2 more times).
- **Read next log:** `F/T ZERO: did not hold` = the driver's zero isn't applying; a high `before` value at
  the step-out pose = still loaded there (then step out further).

### Force limit (8 N) while "stepping 25 mm into the air" to re-zero (D10 00:35, run 2026-12-10_00-33-23)
- **Symptom:** stroke 3 went well for 5 pieces (~1.5 N), piece 6 hit 4.3 N, "not the cheek", then 5.2 N and
  `FORCE LIMIT: 8.0 N` during the step out; routine stopped (the 8 N stop did its job).
- **Cause:** the step out went to the END of the current piece, 25 mm out. Where the cheek bulges along the
  stroke, that diagonal cut into the face. Same move on D10 00:23 ended still pressing, so the re-zero was
  taken under load (phantom 5.5 N after). The "force stayed while moving out" test misread real contact.
- **Fix:** step straight back 25 mm along the brush axis from where the brush is (guarded, 8 N stop on);
  wait, read the force; above `force_strokes.rezero_max_n` (2 N) = real contact -> skip that stroke without
  re-zeroing; below -> re-zero (checked) and restart the stroke once.

### Setup overlay says "tags 14/15 NOT seen" (and looks frozen) although /aruco_markers lists 14, 15, 16 (D10 01:05)
- **When:** tray in the old orientation; brush only reachable "turned 180", so most grasp/roll checks fail.
- **Cause:** setup_check runs its reach checks on its own thread; every failed IK waited MoveIt's 1 s
  timeout, so a check took several seconds every 2 s and the /aruco_markers callback and the drawing
  rarely ran. Tag freshness was judged by wall time -> "NOT seen". Not a camera/tag problem.
- **Fix:** setup_check's IK timeout 0.1 s (`setup_check.ik_timeout_s`); tags count as seen when the
  marker message is within 2 s of the image being drawn. The routine itself was never affected
  (Enter would have started it).

### Dark cheek reads light, both cheeks get the light pan, dark-side strokes sit by the eye (D10 01:29)
- **Symptom:** `SHADE: right cheek: ITA readings 37, 58` (dark half, normally ~15) and left 51/48 (normally ~80)
  -> differ by 2 deg < `min_difference_deg` 5 -> absolute threshold 28 -> both "light" -> circular pan twice.
  RViz: right-cheek strokes next to the eye. Log: `Face found with the image turned 90 deg`.
- **Pattern:** every run with "image turned 90" (00:19, 01:29) misread the dark cheek; the 00:33 run (face found
  upright) read 16-20 / 81 correctly. The face fit on the turned image put the cheek landmarks off.
- **Fix (code):** when the face isn't found upright, all turns (90/180/270) are tried and the most upright fit
  is kept (eye line level, mouth below the eyes) instead of the first hit.
- **Fix (setup):** place the head / start pose so the face is upright in the camera image (forehead toward the
  top of the image). Then no turn is needed: no "image turned" line in the log.

### Last stroke: "COLLISION ... computer <-> camera_mount", routine stopped with the brush in the gripper (D10 01:54)
- **Symptom:** stroke 2 (4th, right cheek, tilt -15) found the cheek, then the next piece planned into the
  `computer` box (obstacles.yaml, the PC behind the head, y 0.875-1.125 m) with the camera mount -> skipped;
  its planned retreat also flagged the box -> backed off along the brush (worked) -> ROUTINE STOPPED, no put back.
- **Cause:** head placed ~0.70 m out, so the far cheek's strokes put the wrist camera mount within mm of the box.
- **Fix (code):** in demo mode, once the brush-axis back-off succeeds, the routine carries on (put back etc.,
  each move collision-checked). No back-off possible -> stop, as before.
- **Fix (setup):** keep the head ~0.63-0.66 m out (a few cm closer to the robot than 0.70) so the far cheek
  isn't next to the PC.

### Put back: "could not plan to joint configuration (20 tries ...)" after the dark-cheek strokes (D10 02:09)
- **Not the hole check:** `BRUSH IN its holder (hole 16% white)` is only the camera's brush-present reading
  (under the white threshold = "in"); it never stops the run.
- **Cause:** strokes 1-2 ran at tool roll +180. The remembered pickup-lift joints needed the wrist turned back
  half a turn: the direct path hit camera_mount <-> forearm, every free (RRT) path was a 0.8-6.5 m detour
  (refused near the face). Stopped holding the brush.
- **Fix:** the brush lies on the wrist axis, so the same lift pose with wrist 3 turned 180 deg holds it in the
  same place. The put back now takes whichever is closer to the current wrist and turns the grasp with it.
  Log: `PUT BACK: using the lift pose with the wrist turned 180 deg`.

### Dark-cheek strokes came out as dabs (D10 02:06)
- Strokes 1-2 ran 5 and 4 pieces instead of 6: about half their points were cut before planning (keep-out near
  the eye, or no depth on the shiny dark side). Contact was found 11-14 mm off the camera surface there.
- Now logged per stroke: `STROKE k: x/12 points kept, N mm long (cut: keep-out a, no depth b, no surface c)`.
