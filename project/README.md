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
orientation so marker rotation cannot tilt the end effector. Each pat is a quick stroke: a 1.5-second descent from the 0.40 m hover to a
0.12 m stand-off just above the head, a compliant press, and a 1-second retreat.
A full cycle takes about 6 seconds. During the stroke the target may move at up
to 0.5 m/s (`pat_target_speed`); marker tracking stays limited to 0.15 m/s.
Contact force correction is applied only during contact, at up to 3 cm/s
(`pat_contact_speed`). Force feedback uses a damped admittance; the head collider
uses compliant ODE contact settings for stable force feedback. The controller
presses until the force is within 1 N of 10 N for 0.1 seconds (peaks about
10.8 N), then lifts off. If it cannot reach the force target within 5 seconds,
it logs a warning and retreats. If three F/T readings in a row (`pat_abort_samples`;
the sensor runs at 100 Hz) exceed 12 N, it aborts and retreats; a single
over-limit reading is only logged, because the simulated sensor occasionally
reports one-sample spikes of more than 100 N. The task-space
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
5. After `pats_per_cycle` (5) pats, the arm returns to its start pose (phase
   RETURNING), avoiding the box on the way, and publishes
   `/direct_force_controller/cycles_completed`. The driver then clears
   `/conveyor/stopped` and rewinds the belt at 0.1 m/s (`rewind_speed`), so the
   box passes under the arm again. It then reruns from step 1. Set
   `pats_per_cycle: 0` to pat forever instead.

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

The Gazebo window opens looking straight at the arm and conveyor
(`<camera_pose>` in the `<gui>` block of `world/project_world.sdf`).

## Plotting

The launch opens PlotJuggler with `config/plotjuggler_config.xml` (as in
ex2/ex3/ex7; disable with `plotjuggler:=false`) once the controller is active.
Answer Yes to "Start Streaming?": that subscribes to the layout's topics and the
plots scroll live with the simulation, keeping 30 s of history. Answering No
leaves the plots empty, because PlotJuggler then drops the layout's curves. The controller publishes these at
`diagnostics_rate` (100 Hz) under `/direct_force_controller/`:

| Topic | Type | Content |
|---|---|---|
| `force_measured`, `force_desired` | WrenchStamped | Filtered base-frame force at the tool and the wanted force (z is -10 N in CONTACT; both are negative while pressing) |
| `admittance_offset` | Vector3Stamped | Compliant reference offset `z_tilde` from the force loop |
| `pose_error` | TwistStamped | Task-space error (position in m, rotation in rad) |
| `ee_position`, `target_position` | PointStamped | End effector and visual-servo target |
| `pat_phase` | Float64 | 0 searching, 1 approaching, 2 waiting, 3 descending, 4 contact, 5 retreating, 6 aborted, 7 returning |
| `obstacle/clearance` | Float64 | Closest arm distance to the inflated box (capped at 1 m) |
| `obstacle/tool_potential` | Float64 | ex6 tool potential U = k/2 (1/D - 1/Q^2)^2 |
| `obstacle/tool_acceleration` | Vector3Stamped | Tool push, the gradient of that potential (clamped) |
| `obstacle/link_torque` | Float64 | Norm of the null-space link repulsion torque |

The layout has three tabs: Force, Tracking and Obstacle.

## Free obstacle

An orange 0.15 m cube (`movable_obstacle`) floats at (0.25, 0.65, 1.1) m, out
of the arm's way. To bother the arm, select it in Gazebo and drag it with the
Translate tool (T) or Rotate tool (R), for example next to the tool or the
elbow. The model is static, so it stays where it is dropped. The scene bridge
publishes it as `/markers` cube id 3, and the controller avoids every
`project_scene` cube, so the same potential field acts on it as on the belt
box. If it pushes the arm into a force abort, the arm stays in ABORTED until
relaunch.

Gazebo's Contact and ForceTorque systems provide the wrist force sensor on
`/sensor_joint/force_torque`. The launch also starts the camera/force bridges,
ArUco detector, scene-transform bridge, conveyor driver, RViz and PlotJuggler.
