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

Next steps for obstacle avoidance

1. Make the box block the approach path, so the arm must deviate around it. The
   end effector must then avoid it too: add the ex6 field (or the ex6
   pf_velocity idea) to the visual-servo target, deflecting the slew-limited
   target around the inflated box, instead of relying on joint torques fighting
   the stiff task controller.
2. That needs a start pose on the far side of the box (e.g. joint1 rotated) from
   which the head is still visible. The box will occlude the marker during part
   of the approach (the camera sits at about the end-effector's height), so the
   approach must ride through occlusion on the last measured marker pose. Check
   the 6 s stale timeout and the SEARCHING hold behaviour.
3. Optionally make the obstacle really move: a larger conveyor amplitude, or the
   box on its own carriage, so that it sweeps through the arm's workspace.
4. Tidy-ups: the box size is duplicated between the SDF and
   `scene_tf_bridge.py`; the head's RViz marker uses 0.15 m instead of its 0.4 m
   diameter; the tool starts about 7 cm from the inflated box (3-4 Nm of
   repulsion at activation); the ArUco preview window crashed once with an X11
   MIT-SHM error (consider `show_image: false` in the launch).

