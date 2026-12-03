# Compliant Head-Patting Arm

The project combines the FR3 and wrist camera with an ArUco-marked head and a
red obstacle box, both riding a conveyor. The box passes through the spot where
the arm hovers, and an ex6-style potential field moves the arm around it. The
conveyor then stops with the head under the arm, and the arm pats the head. The
`DirectForceController` is the only arm command controller.

Build and launch from the ROS workspace root (`~/ros2_ws`), not from
`src/robo720_2026`. If you previously sourced the nested
`src/robo720_2026/install/setup.bash`, use a fresh terminal so that overlay
does not take precedence:

```bash
cd ~/ros2_ws
colcon build --executor sequential
source install/setup.bash
ros2 launch project robot.launch.py
```

The robot description is the project-local `urdf/project_fr3.urdf.xacro`. It is a
copy of the course `franka_description/urdf/effort_fr3_arm.urdf.xacro` that adds
camera mount, field-of-view and resolution arguments, so `franka_description`
stays identical to the course solution. All gains, force targets and pat
timings are parameters in `config/controllers.yaml`.

The arm starts at the hover spot above the conveyor (flange at (0.72, 0, 1.38)
m, `config/initial_positions.yaml`) and holds it while the conveyor runs. Once
the conveyor has stopped and marker ID 0 is detected, the arm tracks 0.40 m
above the measured marker pose, matching the exercise 5 visual-servo clearance. The project
camera uses a 120-degree horizontal field of view at 960x720 resolution and a
0.12 m lateral wrist mount offset to clear the force sensor. The wider view
keeps the marker in frame as the wrist approaches. The detector uses the
measured 0.1071 m marker width.
Joint 1 starts at 0 radians to match the exercise 5 arm-base yaw.
During visual servoing, the controller holds a fixed downward-facing tool
orientation so marker rotation cannot tilt the end effector. Patting uses a
4-second descent to a 0.12 m stand-off and a 2-second retreat. Contact force
correction is applied only during contact and limited to 1 mm/s to
avoid impact spikes. Force feedback uses a damped admittance; the head collider
uses compliant ODE contact settings for stable force feedback. The controller
holds 10 N within a 1 N tolerance for 0.5 seconds, then retreats. If it cannot
reach the force target within 40 seconds, it logs a warning and retreats; if
measured force exceeds 12 N, it aborts and retreats immediately. The task-space
tracking loop uses the ex7 solution gains: `p_gains` 80/40 and `d_gains` 14/10
(translation/rotation). The head's collision cylinder
matches its visible 0.2 m radius and mass. Marker poses are smoothed; single
position jumps over 0.08 m are
rejected, but the filter re-baselines after five consecutive jumps or tracking
reacquisition. The detector uses tuned adaptive thresholding and a one-frame
image queue to avoid missed and stale frames. The commanded visual target is
limited to 0.15 m/s. Brief tag occlusion by the wrist tool is tolerated using
the last measured pose; if tracking is stale for 6 seconds during approach,
waiting, or descent, the arm returns to the last known hover position and holds
there until the marker is reacquired. During contact, it continues using the
last measured marker pose. The null-space controller uses a damped solve near
singular configurations and a posture spring (`null_space_stiffness`) toward
the joint configuration at activation. Commanded joint torques are capped at
the FR3 effort limits. The force-based reference offset is bounded.

The scenario, run by `scripts/conveyor_driver.py`:

1. The driver waits until `direct_force_controller` is active, then moves the
   belt along +y at 0.05 m/s.
2. The obstacle box (0.10 x 0.10 x 0.52 m, top at z 1.35 m, turned 45 degrees)
   leads the head by 0.45 m and passes through the hover spot. Its top is above
   the tool tip, so without avoidance it hits the tool. With avoidance, the tool
   steps about 0.2 m aside around the box and returns.
3. The belt stops once the box is 0.35 m past the hover spot and the tag is
   detected and reachable: the hover point above the measured marker (TF from
   the camera frame) lies 0.30-0.80 m from the robot's base axis. The driver
   then latches `/conveyor/stopped` true.
4. The controller (with `wait_for_conveyor: true`) starts the pat cycle only
   after that signal.

Obstacle avoidance uses the ex6 solution's potential field. For each arm link,
sampled along its length, with D the squared distance to the box inflated by
`obstacle_margin`: K = k_rep (1/D - 1/Q^2) / D^2, and the torque is
K J_p^T 2d for D < Q^2. Repulsion on the arm links is projected into the
dynamically consistent null space, so the elbow moves aside without disturbing
the pat. The tool segment and the wrist camera get the same field, with
`obstacle_ee_repulsion_gain`, as a task-space acceleration K 2d added to the
tracking law. The tool then settles where the field balances the task stiffness.
While searching, the arm holds its start pose, so it returns there once the box
has passed. The box is turned so that its slanted faces push the tool sideways;
a flat face approaching head-on would only push the tool along in front of it. `scene_tf_bridge.py`
publishes the box from Gazebo's pose stream as a `/markers` cube (namespace
`project_scene`, id 2), which the controller reads.

Gazebo's Contact and ForceTorque systems provide the wrist force sensor on
`/sensor_joint/force_torque`. The launch also starts the camera/force bridges,
ArUco detector, scene-transform bridge, conveyor driver, and RViz.
