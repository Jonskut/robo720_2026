# CLAUDE.md

Guidance for working in this repository: the ROBO.720 Advanced Robotics course (Tampere University, autumn 2026). It holds exercises ex1–ex7 and a final project that simulates a Franka FR3 arm in Gazebo, under ROS 2 Humble with ros2_control.

## Environment

- The code runs inside the course dev container: `.devcontainer/`, built on `osrf/ros:humble-desktop-full` with MoveIt, ros2_control, KDL, Eigen, OpenCV, and Ignition Gazebo Fortress (`ros_gz_*`, `ignition.msgs.*`).
- This repo is cloned at `~/ros2_ws/src/robo720_2026`. The colcon workspace root is `~/ros2_ws`.
- Git remotes: `origin` is the student fork (`Jonskut/robo720_2026`) and `upstream` is the course repo (`tau-alma/robo720_2026`). Branches are named `<name>/<topic>`; project work is on `jone/project`. `git_ohjeet.txt` (in Finnish) describes the branch and merge workflow.

## Build and run

Always build from the workspace root, never from inside `src/robo720_2026`:

```bash
cd ~/ros2_ws
colcon build --executor sequential          # or: --packages-select project
source install/setup.bash
ros2 launch project robot.launch.py
```

- Running colcon from inside `src/robo720_2026` creates nested `build/`, `install/` and `log/` directories (ignored by git). If anyone sources a nested `install/setup.bash`, it shadows the real overlay. Delete those directories and open a fresh terminal.
- Rebuild after changing `config/`, `launch/`, `world/` or `model/`. `project` installs them by copy, without `--symlink-install`.
- The repo has no unit tests. To verify a change, launch the simulation and watch the controller logs: the phase transitions and the force abort messages.
- A stale `ign gazebo server` left over from an earlier launch keeps `/controller_manager` alive, and the spawners then fail with "Failed loading controller". To test without disturbing another running sim, set `ROS_DOMAIN_ID`, `IGN_PARTITION` and `GZ_PARTITION` to unused values before `ros2 launch`.
- Exercise launches, from each exercise's `README.md`:
  - `ros2 launch ex3 robot.launch.py`
  - `ros2 launch ex4 {gc_pd,joint_velocity_controller,kinematic_controller}.launch.py`
  - `ros2 launch ex5 robot.launch.py`
  - `ros2 launch ex6 robot.launch.py controller_name:=pf_effort_controller`
  - `ros2 launch ex7 {impedance,admittance,direct_force}_controller.launch.py`
- Manual goals: `ros2 run goal_publishers goal_pose_publisher.py` publishes `/goal_pose`.

## Packages

| Package | Role |
|---|---|
| `franka_kdl` | Shared library. `Solver` wraps KDL for FK, IK, velocity IK, the Jacobian and its derivative, M/G/C dynamics, and a damped pseudo-inverse. `robot_constants.hpp` defines `NUM_JOINTS=7`, `NUM_TASK=6`, `Vector6d` and `Vector7d`. Every controller uses it. |
| `franka_description` | FR3 URDF/xacro and meshes. Kept identical to the course solution; do not edit it for project needs. The entry point is `urdf/effort_fr3_arm.urdf.xacro`, with args `sim_ignition`, `effort_commands`, `end_effector` (`ft_sensor` or the hand), `camera`, `initial_positions_file` and `simulation_controllers`. |
| `ex1` | Plain C++ kinematics exercise, with no ROS node. |
| `ex2` | Gazebo and MoveIt launch, using `franka_gripper_moveit`. |
| `ex3`–`ex7` | ros2_control controller plugins, one per exercise: a joint PD controller (ex3); gravity-compensated PD and kinematic controllers (ex4); a visual-servo controller (ex5); potential-field obstacle avoidance (ex6); impedance, admittance and direct-force control (ex7). |
| `goal_publishers` | Test input nodes: `goal_pose_publisher.py`, `pose_trajectory_publisher.py`, `fake_wrench_publisher.py`, and the C++ `trajectory_publisher`. |
| `custom_msgs`, `ros_ign_scene_bridge` | `Obstacle` and `ObstacleArray` messages, plus a C++ bridge from the Ignition scene to ROS. Used by ex6. |
| `franka_gripper_moveit` | MoveIt Setup Assistant config. |
| `project` | The final project, described below. |

Each controller plugin follows the same pattern:
- a class deriving from `controller_interface::ControllerInterface`;
- registration in `controllers_plugin.xml` and `pluginlib_export_plugin_description_file`;
- the type declared in the package's controllers YAML, which the xacro receives through `simulation_controllers:=`.

On the non-realtime side, subscriber callbacks write into `realtime_tools::RealtimeBuffer<std::shared_ptr<T>>`, and `update()` reads with `readFromRT()`. Runtime-toggled flags are `std::atomic`.

## Final project (`project/`)

The task is a compliant head-patting arm. The FR3 has a wrist camera and a force/torque sensor. It detects an ArUco marker on a head riding a conveyor, hovers above the head, pats it with controlled force, and then retreats. `project/AGENTS.md` holds the assignment spec and progress log. `project/README.md` describes the tuned behaviour.

**Hard rule:** `project/DirectForceController` (`src/direct_force_controller.cpp`) is the only arm command controller; it runs alongside `joint_state_broadcaster`. Never add or spawn a second arm command controller. Put new features inside this controller.

What `launch/robot.launch.py` starts:
- Gazebo with `world/project_world.sdf` (world `project_world`; a `conveyor` model with a `belt_slider` joint; a head carrying ArUco ID 0 from `model/head_marker`).
- `robot_state_publisher`, a `ros_gz_sim create` spawn, and the controller spawners. The robot description is `urdf/project_fr3.urdf.xacro`, the project's copy of the franka xacro that adds the `camera_xyz`, `camera_fov` and `camera_image_width/height` args. The launch sets a 120° view at 960×720, mounted at `0 -0.12 0.09` from link 7, clear of the force sensor.
- A `ros_gz_bridge` for these topics:
  - `/camera/image` and `/camera/camera_info`
  - `/world/project_world/pose/info`, as a TFMessage
  - `/model/conveyor/joint/belt_slider/cmd_pos`
  - `/sensor_joint/force_torque`
- `scripts/pose_estimate.py`: OpenCV ArUco detection (`DICT_4X4_50`, marker 0.1071 m). It publishes `/marker_pose` as a `Float64MultiArray` of 12 values, the row-major R followed by t, giving the marker pose in the camera optical frame.
- `scripts/conveyor_driver.py`: a sinusoidal conveyor command, 0.02 m amplitude over a 60 s period.
- `scripts/scene_tf_bridge.py`: republishes the Gazebo world poses to `/tf` and `/markers` for RViz.
- RViz with `config/config.rviz`.

### What the controller does

The controller runs at 1 kHz, sends effort commands, and reads position and velocity state.

1. **Marker pose.** FK on the camera chain (`base` to `fr3_camera_link_optical`) gives the base-to-camera transform, which is composed with the marker pose from `/marker_pose`. The result is low-pass filtered (α=0.35). Jumps over 0.08 m are rejected, but the filter re-baselines after five consecutive rejections or after a reacquisition. The marker counts as stale after a timeout.
2. **Visual-servo target.** The target is the marker position plus (0, `marker_offset_y`, z-offset), with a fixed downward tool orientation. The target moves at most 0.15 m/s.
3. **Pat state machine** (`PatPhase`):
   - `SEARCHING` to `APPROACHING` to `WAITING` to `DESCENDING` (4 s down to `pat_contact_offset`) to `CONTACT` to `RETREATING` (2 s).
   - `CONTACT` holds `pat_contact_force` within ±1 N for 0.5 s; it times out after 40 s.
   - Any force above `pat_max_force` sends the arm to `RETREATING` and then `ABORTED`.
   - A stale marker during an approach or a pat makes the arm return to the hover point.
4. **Force loop.** The F/T reading is low-pass filtered and rotated into the base frame. In `CONTACT`, a damped admittance (gains `Mt_`, `KPt_`, `KDt_`) turns the force error into a bounded reference offset `z_tilde_`: at most 5 cm, and at most 1 mm/s along z. `Tg_` is the goal with that offset added.
5. **Task-space inverse dynamics.** The loop is critically damped at `wn_=4` rad/s, rising to 8 rad/s in contact. It adds damped null-space torque and optional obstacle repulsion. Torques are clamped to the FR3 effort limits.

Every gain, force target and timing is a parameter in `config/controllers.yaml`, following the convention of the solution exercises. Do not hard-code tuning values in C++.
- Task space: `task_frequency`, `contact_task_frequency`, `damping_ratio`
- Force: `use_force_measurement` (can be toggled at runtime with `ros2 param set`), `admittance_mass`, `admittance_frequency`, `admittance_damping_ratio`, `selection_matrix`, and `desired_force` (used only when patting is off)
- Visual servo: `visual_servo_enabled`, `marker_offset_z/y`, `camera_link`
- Pat: `patting_enabled`, `pat_contact_offset`, `pat_contact_force`, `pat_max_force`, `pat_force_tolerance`, `pat_force_hold_duration`, `pat_contact_timeout`, `pat_descend_duration`, `pat_retreat_duration`
- Obstacles: `obstacle_avoidance_enabled` (currently **false** by design; see below), `obstacle_*`

The force/torque reading is rotated into the base frame, as in the ex7 solution.

### Roadmap and conventions

- Shared packages (`franka_description`, `franka_kdl`, the exercises) match `upstream/solution`. Make project changes inside `project/`.
- Development follows the order in `AGENTS.md`: sim, then motion, then visual servoing, then compliant patting, then obstacle avoidance (last).
- The conveyor obstacle stays out of the world, and avoidance stays disabled, until patting is validated. Obstacle code that reads `/markers` remains in the controller, inactive.
- Reuse the exercise solutions (`ex4`–`ex7`) rather than writing new code.
- When behaviour or tuning changes, update `project/README.md` and the progress report in `project/AGENTS.md`.

## Status (as of 2026-12-03)

- A smoke test held the 10 N contact target for one full pat cycle (10.19 N peak, no abort). Repeatability over many cycles is unverified.
- The obstacle stays out of the world, and avoidance stays disabled, until repeatable compliant contact is validated. `ros_ign_scene_bridge` is hard-coded to `obstacle_world`, so the project feeds obstacles from `/markers` (published by `scene_tf_bridge.py`) instead.
