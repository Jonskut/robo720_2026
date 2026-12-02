# Compliant Head-Patting Arm

The project combines the FR3 and wrist camera with ArUco head targets and a
moving conveyor. The conveyor-mounted obstacle is intentionally removed and
obstacle avoidance disabled until motion, visual servoing, and compliant
patting are ready; it will be restored as the final integration step. The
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

The controller holds the configured observation pose until it detects marker
ID 0, then tracks 0.40 m above the measured marker pose, matching the exercise 5
visual-servo clearance. The single head is centered on the conveyor. The project
camera uses the exercise 5 settings: an 80-degree horizontal field of view at
640x480 resolution and a 0.12 m lateral wrist mount offset to clear the force
sensor. The detector uses the measured 0.1071 m marker width.
Joint 1 starts at 0 radians to match the exercise 5 arm-base yaw.
During visual servoing, the controller holds a fixed downward-facing tool
orientation so marker rotation cannot tilt the end effector. Patting uses a
4-second descent to a 0.11 m contact offset and a 2-second retreat. The offset
matches the distance from the controller's link-8 target frame to the bottom of
the tool ball. Force feedback uses a damped admittance. The task-space tracking
loop uses a 4 rad/s natural frequency with critical damping; force-admittance
settings remain unchanged. The desired contact force is 10 N for 0.5 seconds;
if measured force exceeds 12 N, the pat is aborted and the controller retreats
to hover. The head's collision cylinder matches its visible 0.2 m radius and
mass. Marker poses are smoothed; single position jumps over 0.08 m are
rejected, but the filter re-baselines after five consecutive jumps or tracking
reacquisition. The detector uses a one-frame image queue to avoid acting on
stale frames. The commanded visual target is limited to 0.15 m/s. If tracking
is stale for 0.5 seconds during approach, waiting, descent, or contact, the arm
returns to the last known hover position and holds there until the marker is
reacquired. The null-space controller uses a damped solve near singular
configurations, and commanded joint torques are capped at the FR3 effort
limits. The force-based reference offset is bounded.

The conveyor oscillates over a 0.02 m amplitude with a 60-second period to keep
the centered target movement small and slow. Obstacle-avoidance code remains in
the controller but is inactive while `obstacle_avoidance_enabled` is false.

Gazebo's Contact and ForceTorque systems provide the wrist force sensor on
`/sensor_joint/force_torque`. The launch also starts the camera/force bridges,
ArUco detector, scene-transform bridge, conveyor driver, and RViz.
