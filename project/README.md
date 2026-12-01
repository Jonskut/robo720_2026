# Compliant Head-Patting Arm

The project combines the FR3 and wrist camera with ArUco head targets and a
moving conveyor. The conveyor-mounted obstacle is intentionally removed and
obstacle avoidance disabled until motion, visual servoing, and compliant
patting are ready; it will be restored as the final integration step. The
`DirectForceController` is the only arm command controller.

Build and launch from the ROS workspace:

```bash
colcon build --base-paths \
  src/robo720_2026/franka_description \
  src/robo720_2026/franka_kdl \
  src/robo720_2026/project \
  --packages-up-to project
source install/setup.bash
ros2 launch project robot.launch.py
```

The controller holds the configured observation pose until it detects marker
ID 0, then tracks 0.35 m above the measured marker pose. The project camera
uses an 80-degree horizontal field of view and a lateral wrist mount offset to
keep the tag clear of the tool. Patting is configured as a slow 4-second
descent to a 0.11 m contact offset and a 2-second retreat. The offset matches
the distance from the controller's link-8 target frame to the bottom of the
tool ball. Force feedback uses a damped admittance; if measured force exceeds
6 N, the pat is aborted and the controller retreats to hover. It holds the last
base-frame target through detection dropouts of up to 8 seconds; the slower
conveyor limits target drift during this interval. The desired contact force
is 1.5 N for 0.5 seconds, and the force-based reference offset is bounded.

The conveyor oscillates over a 0.05 m amplitude with a 24-second period to keep
head targets slower and easier to track. Obstacle-avoidance code remains in the
controller but is inactive while `obstacle_avoidance_enabled` is false.

Gazebo's Contact and ForceTorque systems provide the wrist force sensor on
`/sensor_joint/force_torque`. The launch also starts the camera/force bridges,
ArUco detector, scene-transform bridge, conveyor driver, and RViz.
