# CLAUDE.md

Guidance for working in this repository: the ROBO.720 Advanced Robotics course (Tampere University, autumn 2026). It holds exercises ex1–ex7 and a final project that simulates a Franka FR3 arm in Gazebo, under ROS 2 Humble with ros2_control.

Your (claude) objective is to make the project, making changes only in project/.

Do not write git commits, or anything else. You can suggest when it would be a good idea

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

- Builds run from the wrong directory leave `build/`, `install/` and `log/` inside the repo. `.gitignore` ignores them (`**/build`, `**/install`, `**/log`); delete any that appear. A sourced nested `install/setup.bash` shadows the real overlay; open a fresh terminal to clear it.
- Rebuild after changing `config/`, `launch/`, `world/` or `model/`. `project` installs them by copy, without `--symlink-install`.
- The repo has no unit tests. To verify a change, launch the simulation (add `plotjuggler:=false` for headless runs) and watch the logs: the conveyor driver's progress and stop message, the controller's `Obstacle avoidance active` lines, the pat phase transitions and the force abort messages. A full scenario (belt run, box pass, stop, two or three pats) takes about 150 s.
- To test without disturbing a running simulation, isolate the launch: `ROS_DOMAIN_ID=77 IGN_PARTITION=test GZ_PARTITION=test ros2 launch project robot.launch.py`. Make sure no stale `ign gazebo` server is left over from an earlier run.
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
| `franka_description` | FR3 URDF/xacro and meshes. The entry point is `urdf/effort_fr3_arm.urdf.xacro`, with args `sim_ignition`, `effort_commands`, `end_effector` (`ft_sensor` or the hand), `camera`, `initial_positions_file` and `simulation_controllers`. |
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
- Gazebo with `world/project_world.sdf` (world `project_world`). The `conveyor` model has a prismatic `belt_slider` joint (along +y, 0 to 1.2 m). Fixed to the belt are a head (`head_0_link`, carrying ArUco ID 0 from `model/head_marker`) and, 0.45 m ahead of it, a red obstacle box (`obstacle_link`, 0.10 x 0.10 x 0.52 m, top at z 1.35 m, turned 45 degrees). A separate static model `movable_obstacle` (orange 0.15 m cube at (0.25, 0.65, 1.1) m, out of the way) is there for the user to drag around in Gazebo to disturb the arm.
- The robot description `urdf/project_fr3.urdf.xacro`: a project-local copy of `franka_description`'s xacro that adds the `camera_xyz`, `camera_fov` and `camera_image_width/height` args.
- `robot_state_publisher`, a `ros_gz_sim create` spawn, and the controller spawners. The arm starts at the hover spot (flange at (0.72, 0, 1.38) m, `config/initial_positions.yaml`).
- A `ros_gz_bridge` for these topics:
  - `/camera/image` and `/camera/camera_info`
  - `/world/project_world/pose/info`, as a TFMessage
  - `/model/conveyor/joint/belt_slider/cmd_pos`
  - `/sensor_joint/force_torque`
- `scripts/pose_estimate.py`: OpenCV ArUco detection (`DICT_4X4_50`, marker 0.1071 m). It publishes `/marker_pose` as a `Float64MultiArray` of 12 values, the row-major R followed by t, giving the marker pose in the camera optical frame. An empty array means no detection. The preview window is off (`show_image: false`), because it crashed on X11.
- `scripts/conveyor_driver.py`: it waits until `direct_force_controller` is active and moves the belt at 0.05 m/s. It stops once the box is 0.35 m past the hover spot and the tag is detected and reachable: the hover point above the measured marker, found through TF from the camera frame, lies 0.30-0.80 m from the base axis. It then latches `/conveyor/stopped` (std_msgs/Bool, transient local). When `/direct_force_controller/cycles_completed` (std_msgs/Int32, transient local) goes up, it publishes `/conveyor/stopped` false and rewinds the belt to 0 at `rewind_speed` (0.1 m/s); the box passes under the arm again. It then waits `start_delay` and reruns the scenario, keeping the first `hover_y`. It runs on wall time, because nothing bridges `/clock`; a node with `use_sim_time` and a timer never ticks here.
- `scripts/scene_tf_bridge.py`: republishes the Gazebo poses to `/tf` and `/markers`. Gazebo reports link poses relative to the model, so it composes conveyor * link. The belt box is the `/markers` cube with ns `project_scene` and id 2 (the conveyor driver reads it); the movable box is cube id 3. The controller avoids every `project_scene` cube. Both sizes are duplicated from the SDF.
- RViz with `config/config.rviz`.
- The Gazebo GUI is the `<gui>` block at the top of `world/project_world.sdf`: the stock Fortress `gui.config` plugins with only the 3D view's `<camera_pose>` changed (x y z roll pitch yaw). It lives in the SDF because a standalone `gui.config` has no single root element, so strict XML tools reject it. It is aimed straight at the arm and conveyor, at (0.45, -0.1, 0.95) m from 3.2 m away. To aim at point T from distance d, elevation p and azimuth a: camera = T + d·(cos p cos a, cos p sin a, sin p), RPY (0, p, a+π). The same formula converts an RViz orbit view (T = focal point, a = yaw).
- PlotJuggler with `config/plotjuggler_config.xml` (Force, Tracking and Obstacle tabs), started once the controller spawner exits; skip it with `plotjuggler:=false`. Answer Yes to "Start Streaming?". In PlotJuggler 3.17 that prompt is the only way to stream with the layout's curves kept; `--start_streamer` only preselects the plugin. The controller publishes the plotted diagnostics under `/direct_force_controller/` (`force_measured`, `force_desired`, `pose_error`, `pat_phase`, `obstacle/*`, ...) at `diagnostics_rate`, using `realtime_tools::RealtimePublisher`.

### What the controller does

The controller runs at 1 kHz, sends effort commands, and reads position and velocity state.

1. **Marker pose.** FK on the camera chain (`base` to `fr3_camera_link_optical`) gives the base-to-camera transform, which is composed with the marker pose from `/marker_pose`. The result is low-pass filtered (α=0.35). Jumps over 0.08 m are rejected, but the filter re-baselines after five consecutive rejections or after a reacquisition. The marker counts as stale after a timeout.
2. **Visual-servo target.** The target is the marker position plus (0, `marker_offset_y`, z-offset), with a fixed downward tool orientation. The target moves at most 0.15 m/s.
3. **Pat state machine** (`PatPhase`):
   - In `SEARCHING` the arm holds the goal pose, which defaults to the pose at activation, and stays stiff. It moves to `APPROACHING` only when the marker is fresh and, with `wait_for_conveyor`, after `/conveyor/stopped` is true.
   - `SEARCHING` to `APPROACHING` to `WAITING` to `DESCENDING` (1.5 s down to `pat_contact_offset`) to `CONTACT` to `RETREATING` (1 s). A pat cycle takes about 6 s.
   - `CONTACT` presses at up to `pat_contact_speed` until `pat_contact_force` is within ±1 N for 0.1 s; it times out after 5 s.
   - The visual target is slew-limited to 0.15 m/s while tracking, and to `pat_target_speed` (0.5 m/s) during the pat stroke.
   - After `pats_per_cycle` (5; 0 = never) pats, counted on each CONTACT exit, `RETREATING` goes to `RETURNING` (phase 7 on `pat_phase`) instead of `WAITING`. The controller clears `conveyor_stopped_` itself and targets the goal pose like `SEARCHING`, with the obstacle field active. After 0.5 s within 3 cm of it, it goes to `SEARCHING` and bumps `~/cycles_completed`. The publish retries `trylock` until it succeeds.
   - `pat_abort_samples` (3) consecutive F/T readings above `pat_max_force` send the arm to `RETREATING` and then `ABORTED`. The sensor runs at 100 Hz, so the controller counts new messages, not ticks.
   - A stale marker during an approach or a pat makes the arm return to the hover point.
4. **Force loop.** The F/T reading is low-pass filtered and rotated into the base frame, as in ex7. In `CONTACT`, a damped admittance (gains `Mt_`, `KPt_`, `KDt_`) turns the force error into a bounded reference offset `z_tilde_`: at most 5 cm, and at most `pat_contact_speed` along z. `Tg_` is the goal with that offset added.
5. **Task-space inverse dynamics.** The loop uses unit mass and the per-axis ex7 gains `p_gains` [80, 80, 80, 40, 40, 40] and `d_gains` [14, 14, 14, 10, 10, 10] from `config/controllers.yaml`. The null-space torque is a posture spring toward the activation pose, projected with N = I - Jᵀ J̄ᵀ, the dynamically consistent projector. Torques are clamped to the FR3 effort limits.
6. **Obstacle avoidance (ex6 potential field).** Every link is sampled along its length against the box, inflated by `obstacle_margin`. With D the squared distance, K = k (1/D - 1/Q²)/D².
   - Link repulsion K J_pᵀ 2d goes through N, with gain `obstacle_repulsion_gain`.
   - The tool segment and the camera point get K 2d as a task-space acceleration added to the tracking law, with gain `obstacle_ee_repulsion_gain`. This makes the tool step aside.
   - KDL pitfall: `JntToCart`/`JntToJac` with segment number n give the tip of segment n-1.

Parameters live in `config/controllers.yaml`:
- `visual_servo_enabled`, `marker_offset_z/y`, `camera_link`
- `patting_enabled`, `pat_contact_offset`, `pat_contact_force`, `pat_max_force`
- `null_space_stiffness/damping`, the admittance parameters, `selection_matrix`
- `wait_for_conveyor`, `obstacle_avoidance_enabled` (true), `obstacle_*`

`use_force_measurement` can be toggled at runtime with `ros2 param set`.

### Roadmap and conventions

- Development follows the order in `AGENTS.md`: sim, then motion, then visual servoing, then compliant patting, then obstacle avoidance (last).
- All roadmap steps are implemented. Remaining ideas and tidy-ups are listed under "Next steps" at the end of `AGENTS.md`.
- Reuse the exercise solutions (`ex4`–`ex7`) rather than writing new code.
- When behaviour or tuning changes, update `project/README.md` and the progress report in `project/AGENTS.md`.

## Known issues (as of 2026-12-03)

- The box is turned 45 degrees on purpose. A flat face approaching the tool head-on gives a repulsion along the travel direction only, so the field drags the tool along in front of the box instead of moving it aside.
- Occasional force spikes of more than 100 N appear in mid-press. They are single sensor readings and look like a simulation glitch. The abort debounce (`pat_abort_samples`) rides through them; the root cause is not investigated.
- The FR3's elbow self-motion buys only about 2 cm near the pat pose, so link-only avoidance cannot clear a box placed directly under the forearm.
