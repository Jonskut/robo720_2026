# Compliant Head-Patting Arm

The project combines the FR3 and wrist camera with an ArUco-marked head and a
red obstacle box, both riding a moving conveyor. The arm pats the head while an
ex6-style potential field keeps its links clear of the box. The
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

The controller holds the configured observation pose until it detects marker
ID 0, then tracks 0.40 m above the measured marker pose, matching the exercise 5
visual-servo clearance. The single head is centered on the conveyor. The project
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

The conveyor oscillates over a 0.02 m amplitude with a 60-second period to keep
the centered target movement small and slow. The belt is 0.57 m wide, reaching
toward the robot. The obstacle box (0.12 x 0.16 x 0.47 m, top at z 1.30 m) rides
on the belt between the robot and the head, beside the forearm's path. Without
avoidance, the forearm passes within the 6 cm link margin of the box while patting.

Obstacle avoidance uses the ex6 solution's potential field. For each arm link,
sampled along its length, with D the squared distance to the box inflated by
`obstacle_margin`: K = k_rep (1/D - 1/Q^2) / D^2, and the torque is
K J_p^T 2d for D < Q^2. Repulsion on the arm links is projected into the
dynamically consistent null space, so the elbow moves aside without disturbing
the pat. Repulsion on the tool segment is applied directly. `scene_tf_bridge.py`
publishes the box from Gazebo's pose stream as a `/markers` cube (namespace
`project_scene`, id 2), which the controller reads.

Gazebo's Contact and ForceTorque systems provide the wrist force sensor on
`/sensor_joint/force_torque`. The launch also starts the camera/force bridges,
ArUco detector, scene-transform bridge, conveyor driver, and RViz.
