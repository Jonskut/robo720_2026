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
- Based on camera visibility feedback, the project uses an 80-degree camera
  field of view, a lateral wrist-camera mount offset, an adjusted observation
  yaw, and a 0.35 m hover offset. The whole tag stayed visible during a
  12-second smoke test with 94 valid poses from 161 image samples. The conveyor
  moves at a 0.05 m amplitude over a 24-second period. Pat descent/retreat
  currently take 4/2 seconds.
- An earlier, faster patting test produced an excessive force spike. With the
  obstacle removed, a 30-second smoke test reached approach, waiting,
  descending, contact, and retreat; the controller logged a 0.30 N peak during
  its contact phase. This verifies one low-force contact-phase cycle, but
  does not independently confirm physical contact or pat quality.
- Do not add another arm command controller. Validate repeatable compliant
  contact before restoring the obstacle as the final feature.