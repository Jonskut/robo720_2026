Final Project: Compliant Head-Patting Arm

This project combines Exercises 1-7 into a single system. Do not start from scratch. Reuse your solutions from the exercises whenever possible. The project is primarily an integration task.

Development Order
Step 0: Verify the Simulation Environment

Before writing any control code, make sure:

Gazebo launches correctly.
The FR3 robot is present and controllable.
The conveyor is moving.
Head objects with ArUco markers appear on the conveyor.
The conveyor-mounted moving obstacle is intentionally omitted until the final
feature step, after motion, visual servoing, and compliant patting are ready.
TF frames, camera images, and RViz visualizations are working.

Do not continue until the simulation environment is fully operational.

Step 1: Motion Control (Ex1-4)

Reuse your KDL-based motion controller.

Verify that the robot can:

Track a manually specified Cartesian goal pose.
Maintain a downward-facing end-effector orientation.
Step 2: Visual Servoing (Ex5)

Replace the manual goal with the detected ArUco marker pose.

Verify that the robot:

Detects the marker.
Tracks a moving head.
Waits above the head at a fixed offset.
Step 3: Compliant Patting (Ex7)

Reuse your impedance controller.

Verify that the robot:

Descends toward the head.
Complies during contact.
Performs a gentle pat rather than a rigid push.

Step 4: Obstacle Avoidance (Ex6) — Do This Last

Only after motion, visual servoing, and compliant patting are ready, add
potential-field avoidance using the obstacle pose from Gazebo TF.

Verify that the robot:

Still reaches the goal.
Deviates around the obstacle when necessary.

Visualize the obstacle in RViz using /markers.
Step 5: Integrate Everything

Combine all components:

Detect the head.
Move above it using visual servoing.
Avoid the obstacle if necessary.
Perform a compliant pat.
Return to the waiting position.
Expected Result

The final system should demonstrate:

KDL-based motion control (franka_kdl::Solver)
ArUco visual servoing
Potential-field obstacle avoidance
Impedance-based compliant patting

Build and test one step at a time, verifying each stage before moving to the next. Most of the required functionality already exists in your Exercise 1-7 solutions and should be reused whenever possible.

Progress report (2026-12-01)

- Step 0 is verified: Gazebo, FR3 controllers, conveyor, ArUco detection, camera, TF, and RViz are operational.
- The conveyor-mounted moving obstacle is intentionally absent from the scene
  and obstacle avoidance is disabled until the final feature step.
- The project starts its local `DirectForceController` as the only arm command
  controller (alongside the joint-state broadcaster). Effort commands and the
  Gazebo ForceTorque system publish live sensor data.
- Visual servoing and box-obstacle repulsion code are available in that
  controller. Obstacle avoidance is currently disabled; scene and marker
  bridging cover the conveyor and head targets only.
- The launch camera mount, 120-degree field of view, and 960x720 resolution are
  passed through Xacro; expansion verified the camera at `(0, -0.12, 0.09)`
  relative to link 7, laterally clear of the force sensor. The hover offset is
  0.40 m, matching exercise 5. Joint 1 starts at 0 radians, as in exercise 5.
  A prior probe detected ArUco ID 0 in 427 of 483 frames (88.4%), with a
  144 px median edge margin. The conveyor moves at 0.02 m amplitude over 60
  seconds. Pat descent/retreat take 4/2 seconds.
- The scene now has one head, with marker ID 0 centered on the conveyor; the
  second head and its TF/visualization entries were removed. The controller
  holds a fixed downward-facing end-effector orientation during marker tracking
  instead of deriving tool orientation from the marker frame.
- Visual target updates are now filtered and slew-limited: base-frame marker
  jumps over 0.08 m are ignored, target speed is capped at 0.15 m/s, and
  brief occlusion uses the last measured pose; detection older than 6 seconds
  during a pat phase returns the arm to the last known hover position. Marker
  pose filtering resets after reacquisition.
  The null-space solve is damped near singularities and joint torque commands
  are capped at the FR3 effort limits.
- Task-space tracking gains are now 4 rad/s with critical damping; the
  force-admittance gains remain unchanged to preserve compliant contact.
- A prior run aborted at 7.05 N during retreat. In the latest centered-scene
  45-second smoke test, the controller completed three contact/retreat cycles,
  logging a 0.30 N peak during contact. Physical contact and safe repeatability
  remain unverified. The contact target is now 10 N with a 12 N abort threshold;
  that higher force setting has not yet been validated.
- Do not add another arm command controller. Validate repeatable compliant
  contact before restoring the obstacle as the final feature.

Progress report (2026-12-03)

- The exercises and shared packages (`franka_description`, `franka_kdl`,
  `goal_publishers`, ...) were replaced with the course solution versions. The
  solution `franka_description` has a fixed 60-degree, 640x480 camera, so the
  project now uses its own `urdf/project_fr3.urdf.xacro` with the camera
  arguments. Do not edit `franka_description` for project needs.
- `DirectForceController` follows the solution conventions: gains
  (`p_gains`, `d_gains`, `admittance_*`),
  `selection_matrix`, `desired_force`, pat timings and `use_force_measurement`
  are YAML parameters, with defaults equal to the previous hard-coded values.
  The unused fake-wrench path was removed, and the wrench is rotated into the
  base frame as in the ex7 solution. Task-space gains are now computed even when
  `use_force_measurement` is false.
- Smoke test after the update: a full pat cycle completed, holding the 10 N
  contact target with a 10.19 N peak and no abort. Repeatability over many
  cycles is still unverified.
- Task-space gains raised to the ex7 solution levels: `p_gains`
  [80, 80, 80, 40, 40, 40] and `d_gains` [14, 14, 14, 10, 10, 10], replacing
  the 4 rad/s (8 rad/s in contact) critically damped gains. A 120 s smoke test
  completed two full pat cycles, holding 10 N with a 9.5 N peak and no aborts;
  the approach settles in about 2.6 s.

Progress report (2026-12-03, obstacle avoidance step 1)

- Scene: the belt is widened to 0.57 m toward the robot, and a red obstacle box
  (0.12 x 0.16 x 0.47 m, top z 1.30 m) rides on it between the robot and the
  head, 0.15 m to the side of the forearm. `scene_tf_bridge.py` publishes its TF
  and a `/markers` cube (ns `project_scene`, id 2). Bridge fix: Gazebo pose/info
  gives link poses relative to the model, so the bridge now composes
  conveyor * link. It used to add the belt offset twice, up to 2 cm of error.
- Controller: obstacle repulsion is now the ex6 potential field
  (`obstacle_repulsion_gain` k_rep 4e-6, `obstacle_influence_distance` Q 0.20 m,
  `obstacle_margin` 0.06 m, `max_obstacle_torque` 5 Nm), evaluated at sampled
  points along every link. Link repulsion goes through the null-space projector N;
  tool repulsion is applied directly. Fixed a KDL off-by-one (FK/Jacobian with
  segment number n is the tip of segment n-1). A null-space posture spring
  (`null_space_stiffness` 5) was added: without it, repulsion made the joints
  drift (q7 up to 2.9 rad), and contact aborted at 24 N. The null-space torque
  now uses N instead of N^T.
- Result: with avoidance off, the forearm comes within 0-2.2 cm of the 6 cm link
  margin during each pat. With it on, two 130 s runs each completed two full pats
  (peaks 9.55-9.59 N, no aborts), with 2.2-3.6 cm of margin kept during contact
  (elbow self-motion q1/q3/q5 of about 0.17/-0.19/0.22 rad).
- Limitation found: the FR3's elbow self-motion only buys about 2 cm near the pat
  pose (the wrist is pinned), so a box directly under the forearm makes the pat
  pose infeasible. The current box only threatens the links; it never blocks the
  end-effector's path.

Progress report (2026-12-03, obstacle avoidance step 2: conveyor scenario)

- Scene: the head and the box now ride one after the other along the conveyor
  (+y). The box (0.10 x 0.10 x 0.52 m, top z 1.35 m, turned 45 degrees, 3 cm off
  the head's centre line) leads the head by 0.45 m. The belt is 0.34 m wide and
  2.4 m long; `belt_slider` travels 0 to 1.2 m. The arm starts at the hover spot
  (flange at (0.72, 0, 1.38) m, `config/initial_positions.yaml`). Without
  avoidance the box would hit the tool.
- `conveyor_driver.py`: waits until `direct_force_controller` is active, then
  moves the belt at 0.05 m/s. It stops once the box is 0.35 m past the hover spot
  (box pose from `/markers`) and the tag is detected and reachable (the hover
  point above the measured marker, via TF from the camera frame, lies 0.30-0.80 m
  from the base axis). It then latches `/conveyor/stopped` (std_msgs/Bool,
  transient local). It runs on wall time, because nothing publishes `/clock`.
- Controller: `wait_for_conveyor` (true) gates SEARCHING -> APPROACHING on
  `/conveyor/stopped`. While SEARCHING, the arm holds the goal pose (the pose at
  activation) instead of its current pose, so it stays stiff and returns after
  being pushed. The tool segment, plus the wrist camera point, now gets the ex6
  field as a task-space acceleration (`obstacle_ee_repulsion_gain` 7e-7,
  `max_obstacle_acceleration` 30 m/s^2) added to the tracking law, so it acts
  against Kp directly. Link repulsion stays in the null space.
- Launch: the ArUco preview window is off (`show_image: false`).
- Result: with avoidance on, the tool steps about 0.21 m aside diagonally around
  the box, keeping at least 3.7 cm from the inflated box (about 10 cm from the box
  surface), then returns. The belt stops at 0.81 m and the arm pats repeatedly
  (peaks 9.54-9.55 N, no aborts). With avoidance off, the box hits the tool
  (15.6 N, the pat aborts) and the belt stalls against the arm.
- Why the box is turned: a flat face approaching the tool head-on gives a
  repulsion along the travel direction only, so the field drags the tool along
  in front of the box. The slanted faces of the turned box push it sideways.

Progress report (2026-12-03, faster pat)

- The pat is now a quick stroke instead of a slow press: descent 1.5 s (was 4),
  retreat 1.0 s (was 2), force hold 0.1 s (was 0.5), contact timeout 5 s (was
  40). The compliant z correction in contact may move at `pat_contact_speed`
  0.03 m/s (was a hard-coded 1 mm/s, which made contact take about 37 s). During
  DESCENDING/CONTACT/RETREATING the target speed limit is `pat_target_speed`
  0.5 m/s; marker tracking keeps 0.15 m/s.
- Result: a cycle takes about 6 s wall time (was about 45 s): roughly 2 s down,
  1.6 s pressing, 1.4 s up, 0.7 s waiting. Peaks are 10.7-10.8 N.
- Known issue, ignored for now: one pat in four aborted on a single 147 N
  force reading in mid-press, which a 3 cm/s approach cannot physically cause.
  It looks like a simulation or sensor glitch. If it keeps happening, consider
  requiring the abort force for a few consecutive samples.

Progress report (2026-12-03, force-abort debounce and plotting)

- The force abort now needs `pat_abort_samples` (3) consecutive F/T readings
  above `pat_max_force`. The controller counts new sensor messages (100 Hz),
  not 1 kHz ticks, and logs single over-limit readings as warnings.
- The controller publishes diagnostics under `/direct_force_controller/` at
  `diagnostics_rate` (100 Hz) through realtime publishers: measured and desired
  force, admittance offset, pose error, EE and target position, pat phase,
  obstacle clearance, tool potential, tool push and link torque.
  `config/plotjuggler_config.xml` lays them out in Force, Tracking and Obstacle
  tabs; the launch starts PlotJuggler (`plotjuggler:=false` to skip).
- Result: a 190 s run completed 25 pats (peaks 10.67-10.77 N) with no abort.
  Three single-reading spikes (179.6 N, 18.6 N, 180.6 N) were logged and
  ignored. During the box pass, clearance went down to 2.5 cm and the tool push
  reached its 30 m/s^2 clamp.

- Gazebo now opens with its own camera pose: a `<gui>` block in
  `world/project_world.sdf` holds the stock Fortress GUI plugins with
  `<camera_pose>` changed. It was first a separate `gui.config`, which is not
  well-formed XML (no single root element). It was first matched
  to RViz, then moved left, turned right and zoomed in to look straight at the
  arm and conveyor. PlotJuggler starts after the controller spawner and streams once
  "Start Streaming?" is answered Yes. PlotJuggler 3.17 cannot skip that prompt;
  `--start_streamer` only preselects the plugin, and without the prompt the
  layout's curves are dropped.

Progress report (2026-12-03, free obstacle)

- Added `movable_obstacle`, a static 0.15 m cube at (0.25, 0.65, 1.1) m, out of
  the arm's reach, to drag around in Gazebo. `scene_tf_bridge.py` publishes it
  (TF `movable_obstacle_link`, `/markers` cube id 3), and the controller now
  treats every `project_scene` cube as an obstacle, not only id 2.
- Test: it was moved with `set_pose` (the same request the Translate tool sends)
  next to the hover spot, (0.72, -0.30, 1.25) m. The tool kept 7.5 cm of
  margin, pats continued at about 10.7 N, and after it was moved back, 15 pats
  completed with no abort. One earlier run whose requests had no orientation
  aborted at 26-29 N right after the move back and showed a phantom 2.5 cm
  link3 clearance. It did not recur with full poses.
- Not verified: whether DART moves the static box's collision geometry with
  the pose. The avoidance uses the published pose either way.

Progress report (2026-12-03, repeating cycle)

- After `pats_per_cycle` (5) pats, the controller enters RETURNING (phase 7),
  goes back to the start pose and bumps the latched
  `/direct_force_controller/cycles_completed`. `conveyor_driver.py` then clears
  `/conveyor/stopped`, rewinds the belt at `rewind_speed` (0.1 m/s), so the box
  passes the arm the other way, and reruns the scenario.
- Builds cleanly. The user ran it and confirmed it works. One run aborted
  because the free obstacle had been dropped in the arm's way, which is
  expected: an abort still ends in ABORTED until relaunch.

Next steps

1. Optionally let an abort recover (return to the start pose and rerun the
   belt) instead of staying in ABORTED until relaunch.
2. Tidy-ups: both box sizes are duplicated between the SDF and
   `scene_tf_bridge.py`; `marker_offset_y/z` are duplicated between
   `controllers.yaml` and `conveyor_driver.py`'s defaults.
