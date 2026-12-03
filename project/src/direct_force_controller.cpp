#include "project/direct_force_controller.hpp"
#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <urdf/model.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <kdl/frames.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <Eigen/Geometry>


namespace project {

constexpr std::int64_t kMarkerTimeoutNs = 6000000000LL;


controller_interface::return_type DirectForceController::update(
  const rclcpp::Time& time,
  const rclcpp::Duration& period) {
    const auto phase_name = [](PatPhase phase) {
        switch (phase) {
            case PatPhase::SEARCHING: return "searching";
            case PatPhase::APPROACHING: return "approaching";
            case PatPhase::WAITING: return "waiting";
            case PatPhase::DESCENDING: return "descending";
            case PatPhase::CONTACT: return "contact";
            case PatPhase::RETREATING: return "retreating";
            case PatPhase::ABORTED: return "aborted";
            case PatPhase::RETURNING: return "returning to the start pose";
        }
        return "unknown";
    };

    // Update joint states from hardware state interface
    updateJointStates();

    double dt = period.seconds();
    elapsed_time_ = elapsed_time_ + dt;
    const auto steady_now = std::chrono::steady_clock::now().time_since_epoch();
    const auto now_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(steady_now).count();
    const auto last_seen_ns = marker_last_seen_ns_.load();
    const bool marker_fresh =
        last_seen_ns > 0 && now_ns - last_seen_ns < kMarkerTimeoutNs;
    if (!marker_fresh && marker_detected_.exchange(false)) {
        RCLCPP_WARN(
            get_node()->get_logger(),
            "ArUco marker pose is stale; waiting for reacquisition");
    }

    // Save current state to KDL variables for solvers
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
        q_dot_kdl_(i) = velocity_interface_vals_(i);
    }

    // Current EE pose
    solver_->computeFK(q_kdl_, x_kdl_);

    // Read the goal pose and convert it into KDL Frame
    xd_kdl_ = *rt_goal_pose_buffer_.readFromRT()->get();

    const auto pose_generation = marker_pose_generation_.load();
    if (visual_servo_enabled_ && marker_detected_.load() &&
        pose_generation != marker_processed_generation_) {
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            q_camera_(i) = q_kdl_(i);
        }
        if (camera_solver_->computeFK(q_camera_, T_base_camera_) < 0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to compute camera forward kinematics");
            return controller_interface::return_type::ERROR;
        }

        const auto& T_cam_marker = *rt_marker_pose_buffer_.readFromRT()->get();
        const KDL::Frame candidate_marker_pose = T_base_camera_ * T_cam_marker;
        marker_processed_generation_ = pose_generation;
        const bool reset_marker_filter = marker_filter_reset_.exchange(false);
        if (!has_last_marker_pose_ || reset_marker_filter) {
            last_marker_pose_ = candidate_marker_pose;
            has_last_marker_pose_ = true;
            marker_position_rejections_ = 0;
        } else {
            constexpr double kMaxMarkerPositionStep = 0.08;
            constexpr double kMaxMarkerRotationStep = 0.7;
            constexpr double kPoseFilterAlpha = 0.35;
            constexpr std::size_t kMaxConsecutivePositionRejections = 5;
            const KDL::Vector position_delta =
                candidate_marker_pose.p - last_marker_pose_.p;
            if (position_delta.Norm() <= kMaxMarkerPositionStep) {
                marker_position_rejections_ = 0;
                last_marker_pose_.p =
                    last_marker_pose_.p + kPoseFilterAlpha * position_delta;

                double old_x, old_y, old_z, old_w;
                double new_x, new_y, new_z, new_w;
                last_marker_pose_.M.GetQuaternion(old_x, old_y, old_z, old_w);
                candidate_marker_pose.M.GetQuaternion(new_x, new_y, new_z, new_w);
                Eigen::Quaterniond old_rotation(old_w, old_x, old_y, old_z);
                Eigen::Quaterniond new_rotation(new_w, new_x, new_y, new_z);
                old_rotation.normalize();
                new_rotation.normalize();
                const double rotation_step = 2.0 * std::acos(std::clamp(
                    std::abs(old_rotation.dot(new_rotation)), 0.0, 1.0));
                if (rotation_step <= kMaxMarkerRotationStep) {
                    const Eigen::Quaterniond filtered_rotation =
                        old_rotation.slerp(kPoseFilterAlpha, new_rotation).normalized();
                    last_marker_pose_.M = KDL::Rotation::Quaternion(
                        filtered_rotation.x(), filtered_rotation.y(),
                        filtered_rotation.z(), filtered_rotation.w());
                }
            } else if (++marker_position_rejections_ >= kMaxConsecutivePositionRejections) {
                last_marker_pose_ = candidate_marker_pose;
                marker_position_rejections_ = 0;
            }
        }
    }

    if (visual_servo_enabled_ && has_last_marker_pose_) {
        double target_offset = marker_offset_z_;
        if (patting_enabled_) {
            constexpr double kSettleDuration = 0.25;
            constexpr double kWaitDuration = 0.5;
            const double kDescendDuration = pat_descend_duration_;
            const double kContactTimeout = pat_contact_timeout_;
            const double kForceHoldDuration = pat_force_hold_duration_;
            const double kRetreatDuration = pat_retreat_duration_;

            h_d_.setZero();

            const bool conveyor_ready = !wait_for_conveyor_ || conveyor_stopped_.load();
            if (pat_phase_ == PatPhase::SEARCHING && marker_fresh && conveyor_ready) {
                pat_phase_ = PatPhase::APPROACHING;
                pat_phase_start_ = elapsed_time_;
                pat_settled_time_ = 0.0;
                RCLCPP_INFO(get_node()->get_logger(), "Pat cycle: approaching marker");
            } else if (!marker_fresh &&
                       (pat_phase_ == PatPhase::APPROACHING ||
                        pat_phase_ == PatPhase::WAITING ||
                        pat_phase_ == PatPhase::DESCENDING)) {
                pat_phase_ = PatPhase::RETREATING;
                pat_phase_start_ = elapsed_time_;
                pat_retreat_start_offset_ = pat_current_offset_;
                RCLCPP_WARN(
                    get_node()->get_logger(),
                    "Marker lost; returning to the last known hover position");
            }

            switch (pat_phase_) {
                case PatPhase::SEARCHING:
                    target_offset = marker_offset_z_;
                    break;
                case PatPhase::APPROACHING: {
                    target_offset = marker_offset_z_;
                    const KDL::Vector overhead_position = last_marker_pose_.p +
                        KDL::Vector(0.0, marker_offset_y_, marker_offset_z_);
                    if ((overhead_position - x_kdl_.p).Norm() < 0.04) {
                        pat_settled_time_ += dt;
                    } else {
                        pat_settled_time_ = 0.0;
                    }
                    if (pat_settled_time_ >= kSettleDuration) {
                        pat_phase_ = PatPhase::WAITING;
                        pat_phase_start_ = elapsed_time_;
                        RCLCPP_INFO(get_node()->get_logger(), "Pat cycle: waiting above marker");
                    }
                    break;
                }
                case PatPhase::WAITING:
                    target_offset = marker_offset_z_;
                    if (elapsed_time_ - pat_phase_start_ >= kWaitDuration) {
                        pat_phase_ = PatPhase::DESCENDING;
                        pat_phase_start_ = elapsed_time_;
                        RCLCPP_INFO(get_node()->get_logger(), "Pat cycle: descending");
                    }
                    break;
                case PatPhase::DESCENDING: {
                    const double progress = std::clamp(
                        (elapsed_time_ - pat_phase_start_) / kDescendDuration, 0.0, 1.0);
                    const double smooth_progress =
                        progress * progress * (3.0 - 2.0 * progress);
                    target_offset = marker_offset_z_ +
                        (pat_contact_offset_ - marker_offset_z_) * smooth_progress;
                    if (progress >= 1.0) {
                        pat_phase_ = PatPhase::CONTACT;
                        pat_phase_start_ = elapsed_time_;
                        pat_contact_peak_force_ = 0.0;
                        pat_contact_force_settled_time_ = 0.0;
                        h_d_(2) = -pat_contact_force_;
                        RCLCPP_INFO(get_node()->get_logger(), "Pat cycle: contact phase");
                    }
                    break;
                }
                case PatPhase::CONTACT:
                    target_offset = pat_contact_offset_;
                    h_d_(2) = -pat_contact_force_;
                    if (pat_contact_force_settled_time_ >= kForceHoldDuration ||
                        elapsed_time_ - pat_phase_start_ >= kContactTimeout) {
                        const bool force_target_reached =
                            pat_contact_force_settled_time_ >= kForceHoldDuration;
                        ++pat_count_;
                        pat_phase_ = PatPhase::RETREATING;
                        pat_phase_start_ = elapsed_time_;
                        pat_retreat_start_offset_ = pat_contact_offset_;
                        h_d_.setZero();
                        if (force_target_reached) {
                            RCLCPP_INFO(
                                get_node()->get_logger(),
                                "Pat cycle: force target held; peak measured force %.2f N; "
                                "EE z %.3f m, reference z %.3f m, marker z %.3f m",
                                pat_contact_peak_force_,
                                x_kdl_.p.z(),
                                Tg_.p.z(),
                                last_marker_pose_.p.z());
                        } else {
                            RCLCPP_WARN(
                                get_node()->get_logger(),
                                "Pat cycle: force target not reached within %.1f s; "
                                "measured base Z force %.2f N; peak force %.2f N; "
                                "EE z %.3f m, reference z %.3f m, marker z %.3f m; retreating",
                                kContactTimeout,
                                h_e_(2),
                                pat_contact_peak_force_,
                                x_kdl_.p.z(),
                                Tg_.p.z(),
                                last_marker_pose_.p.z());
                        }
                    }
                    break;
                case PatPhase::RETREATING: {
                    const double progress = std::clamp(
                        (elapsed_time_ - pat_phase_start_) / kRetreatDuration, 0.0, 1.0);
                    const double smooth_progress =
                        progress * progress * (3.0 - 2.0 * progress);
                    target_offset = pat_retreat_start_offset_ +
                        (marker_offset_z_ - pat_retreat_start_offset_) * smooth_progress;
                    if (progress >= 1.0) {
                        const bool cycle_done = !pat_force_abort_ && pats_per_cycle_ > 0 &&
                            pat_count_ >= pats_per_cycle_;
                        pat_phase_ = pat_force_abort_ ? PatPhase::ABORTED :
                            cycle_done ? PatPhase::RETURNING :
                            (marker_fresh ? PatPhase::WAITING : PatPhase::SEARCHING);
                        pat_phase_start_ = elapsed_time_;
                        if (cycle_done) {
                            // The belt restarts only after the arm is back; until the
                            // driver latches /conveyor/stopped again, do not re-approach.
                            conveyor_stopped_.store(false);
                            return_settled_time_ = 0.0;
                            RCLCPP_INFO(
                                get_node()->get_logger(),
                                "Pat cycle: %d pats done; returning to the start pose",
                                pat_count_);
                            pat_count_ = 0;
                        } else {
                            RCLCPP_INFO(
                                get_node()->get_logger(), "Pat cycle: %s (pat %d of %d)",
                                phase_name(pat_phase_), pat_count_, pats_per_cycle_);
                        }
                    }
                    break;
                }
                case PatPhase::ABORTED:
                    target_offset = marker_offset_z_;
                    break;
                case PatPhase::RETURNING:
                    // Target is the start pose (see at_search_pose below); the obstacle
                    // field still acts, so the arm goes around the box on the way.
                    target_offset = marker_offset_z_;
                    if ((xd_kdl_.p - x_kdl_.p).Norm() < 0.03) {
                        return_settled_time_ += dt;
                    } else {
                        return_settled_time_ = 0.0;
                    }
                    if (return_settled_time_ >= 0.5) {
                        pat_phase_ = PatPhase::SEARCHING;
                        pat_phase_start_ = elapsed_time_;
                        ++cycles_completed_;
                        cycles_completed_pending_ = true;
                        RCLCPP_INFO(
                            get_node()->get_logger(),
                            "Back at the start pose; cycle %d complete, waiting for the "
                            "conveyor", cycles_completed_);
                    }
                    break;
            }
            pat_current_offset_ = target_offset;
            if (cycles_completed_pending_ && cycles_completed_pub_ &&
                cycles_completed_pub_->trylock()) {
                cycles_completed_pub_->msg_.data = cycles_completed_;
                cycles_completed_pub_->unlockAndPublish();
                cycles_completed_pending_ = false;
            }
        }
        // While searching (the conveyor is still moving), the arm holds the search
        // pose (the goal pose, by default the pose at activation) instead of chasing
        // the moving marker. Holding a fixed point keeps it stiff, so after the
        // obstacle field pushes it aside it returns to the same spot.
        const bool at_search_pose = patting_enabled_ &&
            (pat_phase_ == PatPhase::SEARCHING || pat_phase_ == PatPhase::RETURNING);
        const bool hold_current_pose = !at_search_pose && !marker_fresh &&
            (!patting_enabled_ || pat_phase_ == PatPhase::ABORTED);
        const KDL::Vector desired_position = at_search_pose ? xd_kdl_.p :
            hold_current_pose ? x_kdl_.p :
            last_marker_pose_.p + KDL::Vector(0.0, marker_offset_y_, target_offset);
        if (!visual_servo_target_initialized_) {
            visual_servo_target_position_ = x_kdl_.p;
            visual_servo_target_initialized_ = true;
        }
        if (hold_current_pose) {
            visual_servo_target_position_ = x_kdl_.p;
        } else {
            // Marker tracking is slew-limited against detection jumps; the pat stroke
            // itself (a smooth vertical profile over a still marker) may move faster.
            constexpr double kMaxVisualTargetSpeed = 0.15;
            const bool pat_stroke = patting_enabled_ &&
                (pat_phase_ == PatPhase::DESCENDING || pat_phase_ == PatPhase::CONTACT ||
                 pat_phase_ == PatPhase::RETREATING);
            const KDL::Vector target_delta =
                desired_position - visual_servo_target_position_;
            const double target_distance = target_delta.Norm();
            const double max_step =
                (pat_stroke ? pat_target_speed_ : kMaxVisualTargetSpeed) *
                std::clamp(dt, 0.0, 0.01);
            if (target_distance > max_step && target_distance > 0.0) {
                visual_servo_target_position_ =
                    visual_servo_target_position_ + (max_step / target_distance) * target_delta;
            } else {
                visual_servo_target_position_ = desired_position;
            }
        }
        xd_kdl_ = KDL::Frame(
            visual_servo_orientation_, visual_servo_target_position_);
    } else if (patting_enabled_) {
        h_d_.setZero();
    }

    if (use_force_measurement_.load()) {
        // Read the force measurement
        h_e_ = *rt_force_torque_.readFromRT()->get();
        const double sensor_force = h_e_.head<3>().norm();  // raw reading, for the abort

        // Low-pass filter force measurement
        h_e_ = h_e_old_ + 0.8 * (h_e_ - h_e_old_);
        h_e_old_ = h_e_;
        const Eigen::Vector3d sensor_force_vector = h_e_.head<3>();

        // Rotate the wrench from the sensor frame to the base frame, keeping the
        // end effector as the reference point (as in the ex7 solution)
        Eigen::Matrix3d R;
        R << x_kdl_.M.data[0], x_kdl_.M.data[1], x_kdl_.M.data[2],
            x_kdl_.M.data[3], x_kdl_.M.data[4], x_kdl_.M.data[5],
            x_kdl_.M.data[6], x_kdl_.M.data[7], x_kdl_.M.data[8];
        h_e_.head<3>() = R * h_e_.head<3>();
        h_e_.tail<3>() = R * h_e_.tail<3>();

        const double measured_force = h_e_.head<3>().norm();
        if (patting_enabled_ && pat_phase_ == PatPhase::CONTACT) {
            pat_contact_peak_force_ = std::max(pat_contact_peak_force_, measured_force);
            if (std::abs(h_e_(2) - h_d_(2)) <= pat_force_tolerance_) {
                pat_contact_force_settled_time_ += dt;
            } else {
                pat_contact_force_settled_time_ = 0.0;
            }
        }
        // Abort only after pat_abort_samples consecutive sensor readings above the
        // limit. The sensor publishes at 100 Hz and update() runs at 1 kHz, so count
        // new messages rather than ticks; a single glitched reading cannot abort.
        const std::uint64_t force_generation =
            force_torque_generation_.load(std::memory_order_acquire);
        if (force_generation != force_torque_processed_generation_) {
            force_torque_processed_generation_ = force_generation;
            if (sensor_force > pat_max_force_) {
                ++pat_over_force_samples_;
                if (pat_over_force_samples_ < pat_abort_samples_) {
                    RCLCPP_WARN(
                        get_node()->get_logger(),
                        "Force reading %.2f N above the %.2f N limit (%d of %d in a row)",
                        sensor_force, pat_max_force_, pat_over_force_samples_,
                        pat_abort_samples_);
                }
            } else {
                pat_over_force_samples_ = 0;
            }
        }
        if (patting_enabled_ && !pat_force_abort_ &&
            pat_over_force_samples_ >= pat_abort_samples_) {
            const char* abort_phase = phase_name(pat_phase_);
            pat_force_abort_ = true;
            if (pat_phase_ != PatPhase::RETREATING) {
                pat_phase_ = PatPhase::RETREATING;
                pat_phase_start_ = elapsed_time_;
                pat_retreat_start_offset_ = pat_current_offset_;
            }
            h_d_.setZero();
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Pat aborted in %s after %d readings above the limit: filtered sensor "
                "force [%.2f, %.2f, %.2f] N, last reading %.2f N, base force [%.2f, %.2f, %.2f] N (%.2f N), "
                "EE [%.3f, %.3f, %.3f] m, target [%.3f, %.3f, %.3f] m, "
                "marker [%.3f, %.3f, %.3f] m; limit %.2f N; retreating",
                abort_phase, pat_over_force_samples_,
                sensor_force_vector.x(), sensor_force_vector.y(), sensor_force_vector.z(),
                sensor_force,
                h_e_(0), h_e_(1), h_e_(2), measured_force,
                x_kdl_.p.x(), x_kdl_.p.y(), x_kdl_.p.z(),
                xd_kdl_.p.x(), xd_kdl_.p.y(), xd_kdl_.p.z(),
                last_marker_pose_.p.x(), last_marker_pose_.p.y(), last_marker_pose_.p.z(),
                pat_max_force_);
        }

        if (patting_enabled_ && pat_phase_ != PatPhase::CONTACT) {
            z_tilde_.setZero();
            z_dot_tilde_.setZero();
        } else {
            const Vector6d force_error =
                patting_enabled_ && pat_phase_ == PatPhase::CONTACT ?
                    h_d_ - h_e_ : h_e_ - h_d_;
            const Vector6d z_acceleration =
                Mt_.ldlt().solve(force_error - KDt_ * z_dot_tilde_ - KPt_ * z_tilde_);
            z_dot_tilde_ += z_acceleration * dt;
            for (int i = 0; i < 6; ++i) {
                const double max_velocity =
                    patting_enabled_ && i == 2 ? pat_contact_speed_ : 0.1;
                z_dot_tilde_(i) =
                    std::clamp(z_dot_tilde_(i), -max_velocity, max_velocity);
            }
            z_tilde_ += z_dot_tilde_ * dt;

            // Clamp the compliant offset so the reference cannot run away
            const double z_limit = 0.05;  // 5 cm / 5 rad maximum offset from the goal
            for (int i = 0; i < 6; ++i) {
                z_tilde_(i) = std::clamp(z_tilde_(i), -z_limit, z_limit);
                if (std::abs(z_tilde_(i)) == z_limit &&
                    z_tilde_(i) * z_dot_tilde_(i) > 0.0) {
                    z_dot_tilde_(i) = 0.0;
                }
            }
        }

        Vector6d z_selected = S_ * z_tilde_;
    
        KDL::Twist z_twist(
            KDL::Vector(z_selected(0), z_selected(1), z_selected(2)),
            KDL::Vector(z_selected(3), z_selected(4), z_selected(5)));

        Tg_ = KDL::addDelta(xd_kdl_,
                            z_twist,
                            1.0);

        KDL::Twist x_error = KDL::diff(x_kdl_, Tg_);
    
        for(int i = 0; i < 6; ++i)
        {
            x_tilde_(i) = x_error(i);
        }
    }
    else {
        // Error in task space
        xe_kdl_ = KDL::diff(x_kdl_, xd_kdl_);
        for (int i = 0; i < 6; ++i) {
            x_tilde_(i) = xe_kdl_(i);
        }
    }

    // Get dynamics parameters and Jacobian
    solver_->compute_dyn_params(q_kdl_, q_dot_kdl_, M_kdl_, G_kdl_, C_kdl_);
    solver_->compute_jac(q_kdl_, J_kdl_);
    solver_->compute_jac_dot(q_kdl_, q_dot_kdl_, J_dot_kdl_);

    // Copy data to Eigen variables for matrix computations
    M_ = M_kdl_.data;
    G_ = G_kdl_.data;
    C_ = C_kdl_.data;
    J_ = J_kdl_.data;
    J_dot_ = J_dot_kdl_.data;
    q_ = q_kdl_.data;
    q_dot_ = q_dot_kdl_.data;

    // Jacobian pseudo-inverse
    solver_->get_damped_pseudo_inverse(J_, J_pinv_);

    // Null space stabilizing torque
    // 7DOF manipulator is redundant so some of the joints might move even
    // when the end effector is in the goal pose. tau_null prohibits this
    // without affecting the pose tracking
    using JointMatrix = Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS>;
    using TaskMatrix = Eigen::Matrix<double, NUM_TASK, NUM_TASK>;
    Eigen::LDLT<JointMatrix> mass_solver(M_);
    if (mass_solver.info() != Eigen::Success) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to factorize the joint-space mass matrix");
        return controller_interface::return_type::ERROR;
    }
    const JointMatrix M_inv = mass_solver.solve(JointMatrix::Identity());
    if (!M_inv.allFinite()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Joint-space mass matrix inverse is not finite");
        return controller_interface::return_type::ERROR;
    }
    TaskMatrix Lambda_inv = J_ * M_inv * J_.transpose();
    Lambda_inv.diagonal().array() += 1e-4;
    Eigen::LDLT<TaskMatrix> task_solver(Lambda_inv);
    if (task_solver.info() != Eigen::Success) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to factorize the damped task-space matrix");
        return controller_interface::return_type::ERROR;
    }
    const Eigen::Matrix<double, NUM_JOINTS, NUM_TASK> J_bar =
        M_inv * J_.transpose() * task_solver.solve(TaskMatrix::Identity());
    const JointMatrix N =
        JointMatrix::Identity() - J_.transpose() * J_bar.transpose();
    // Posture spring + damping, projected with the torque null-space projector N so it
    // does not disturb the end-effector task. The spring gives the null space a
    // stiffness, so obstacle repulsion shifts the elbow instead of making it drift.
    tau_null_ = N * (null_space_stiffness_ * (q_posture_ - q_) - null_space_damping_ * q_dot_);

    // ex6 potential field. The tool's repulsion is a task-space acceleration added
    // to the tracking law, so it acts against the task stiffness Kp directly: the
    // tool steps aside until the field balances the pull back to the target.
    // Link repulsion goes through the dynamically consistent null space
    // (N = I - J^T J_bar^T, so J_bar^T N = 0): the elbow moves clear of the box
    // without disturbing the end-effector task.
    Vector7d link_torque = Vector7d::Zero();
    Vector6d obstacle_acceleration = Vector6d::Zero();
    if (obstacle_avoidance_enabled_) {
        Eigen::Vector3d ee_acceleration;
        if (!compute_obstacle_repulsion(link_torque, ee_acceleration)) {
            return controller_interface::return_type::ERROR;
        }
        obstacle_acceleration.head<3>() = ee_acceleration;
    }

    // Task-space inverse dynamics (zero desired acceleration)
    x_dot_ = J_ * q_dot_;
    x_dot_tilde_ = -x_dot_;

    u_ = J_pinv_ * Md_.inverse() *
        (Kd_ * x_dot_tilde_
        + Kp_ * x_tilde_
        + Md_ * obstacle_acceleration
        - Md_ * (J_dot_ * q_dot_));

    tau_pos_ = M_ * u_ + C_ + G_;

    tau_ = tau_pos_ + tau_null_;
    const Vector7d link_obstacle_torque =
        obstacle_avoidance_enabled_ ? Vector7d(N * link_torque) : Vector7d::Zero();
    publish_diagnostics(time, obstacle_acceleration.head<3>(), link_obstacle_torque.norm());
    if (obstacle_avoidance_enabled_) {
        tau_ += link_obstacle_torque;
        if ((link_obstacle_torque.norm() > 0.05 || obstacle_acceleration.norm() > 0.05) &&
            elapsed_time_ - obstacle_log_time_ >= 0.5) {
            obstacle_log_time_ = elapsed_time_;
            RCLCPP_INFO(
                get_node()->get_logger(),
                "Obstacle avoidance active (%s): clearance %.3f m at %s, tool push "
                "[%.2f %.2f %.2f] m/s^2, link torque %.2f Nm, EE [%.3f %.3f %.3f] m, "
                "EE offset from target %.3f m",
                phase_name(pat_phase_), obstacle_min_distance_,
                chain_.getSegment(obstacle_min_segment_).getName().c_str(),
                obstacle_acceleration(0), obstacle_acceleration(1), obstacle_acceleration(2),
                link_obstacle_torque.norm(),
                x_kdl_.p.x(), x_kdl_.p.y(), x_kdl_.p.z(),
                x_tilde_.head<3>().norm());
        }
    }

    constexpr std::array<double, NUM_JOINTS> kJointEffortLimits{
        87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};
    if (!tau_.allFinite()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Refusing to send a non-finite joint torque command");
        return controller_interface::return_type::ERROR;
    }

    // Send torque commands to the hardware command interface
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        command_interfaces_[i].set_value(
            std::clamp(tau_(i), -kJointEffortLimits[i], kJointEffortLimits[i]));
    }

    return controller_interface::return_type::OK;
}

CallbackReturn DirectForceController::on_init() {
    // Get parameters from franka_controllers.yaml
    try {
        joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
        command_interface_types_ = auto_declare<std::vector<std::string>>(
            "command_interfaces", command_interface_types_);
        state_interface_types_ = auto_declare<std::vector<std::string>>(
            "state_interfaces", state_interface_types_);

        root_link_ = auto_declare<std::string>("root_link", root_link_);
        tip_link_ = auto_declare<std::string>("tip_link", tip_link_);
        camera_link_ = auto_declare<std::string>("camera_link", "fr3_camera_link_optical");
        visual_servo_enabled_ = auto_declare<bool>("visual_servo_enabled", false);
        obstacle_avoidance_enabled_ = auto_declare<bool>("obstacle_avoidance_enabled", false);
        patting_enabled_ = auto_declare<bool>("patting_enabled", false);
        marker_offset_z_ = auto_declare<double>("marker_offset_z", 0.4);
        marker_offset_y_ = auto_declare<double>("marker_offset_y", -0.1);
        pat_contact_offset_ = auto_declare<double>("pat_contact_offset", 0.12);
        pat_contact_force_ = auto_declare<double>("pat_contact_force", 10.0);
        pat_max_force_ = auto_declare<double>("pat_max_force", 12.0);
        pat_abort_samples_ = auto_declare<int>("pat_abort_samples", pat_abort_samples_);
        pats_per_cycle_ = auto_declare<int>("pats_per_cycle", pats_per_cycle_);
        diagnostics_rate_ = auto_declare<double>("diagnostics_rate", diagnostics_rate_);
        pat_force_tolerance_ = auto_declare<double>("pat_force_tolerance", 1.0);
        pat_force_hold_duration_ = auto_declare<double>("pat_force_hold_duration", 0.5);
        pat_contact_timeout_ = auto_declare<double>("pat_contact_timeout", 40.0);
        pat_descend_duration_ = auto_declare<double>("pat_descend_duration", 4.0);
        pat_retreat_duration_ = auto_declare<double>("pat_retreat_duration", 2.0);
        pat_contact_speed_ = auto_declare<double>("pat_contact_speed", pat_contact_speed_);
        pat_target_speed_ = auto_declare<double>("pat_target_speed", pat_target_speed_);

        p_gains_ = auto_declare<std::vector<double>>("p_gains", p_gains_);
        d_gains_ = auto_declare<std::vector<double>>("d_gains", d_gains_);
        admittance_mass_ = auto_declare<double>("admittance_mass", admittance_mass_);
        admittance_frequency_ =
            auto_declare<double>("admittance_frequency", admittance_frequency_);
        admittance_damping_ratio_ =
            auto_declare<double>("admittance_damping_ratio", admittance_damping_ratio_);
        selection_matrix_ =
            auto_declare<std::vector<double>>("selection_matrix", selection_matrix_);
        desired_force_ = auto_declare<std::vector<double>>("desired_force", desired_force_);
        use_force_measurement_.store(auto_declare<bool>("use_force_measurement", true));

        if (selection_matrix_.size() != NUM_TASK || desired_force_.size() != NUM_TASK ||
            p_gains_.size() != NUM_TASK || d_gains_.size() != NUM_TASK) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "p_gains, d_gains, selection_matrix and desired_force must have %zu elements",
                NUM_TASK);
            return CallbackReturn::ERROR;
        }
        const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
        if (!std::all_of(p_gains_.begin(), p_gains_.end(), positive) ||
            !std::all_of(d_gains_.begin(), d_gains_.end(), positive) ||
            !positive(admittance_mass_) ||
            !positive(admittance_frequency_) || !positive(admittance_damping_ratio_) ||
            !positive(pat_force_tolerance_) || !positive(pat_force_hold_duration_) ||
            !positive(pat_contact_timeout_) || !positive(pat_descend_duration_) ||
            !positive(pat_retreat_duration_) || !positive(pat_contact_speed_) ||
            !positive(pat_target_speed_)) {
            RCLCPP_ERROR(get_node()->get_logger(), "Gains and pat timings must be positive");
            return CallbackReturn::ERROR;
        }
        obstacle_influence_distance_ =
            auto_declare<double>("obstacle_influence_distance", 0.25);
        obstacle_repulsion_gain_ =
            auto_declare<double>("obstacle_repulsion_gain", obstacle_repulsion_gain_);
        obstacle_margin_ = auto_declare<double>("obstacle_margin", obstacle_margin_);
        max_obstacle_torque_ = auto_declare<double>("max_obstacle_torque", 10.0);
        obstacle_ee_repulsion_gain_ =
            auto_declare<double>("obstacle_ee_repulsion_gain", obstacle_ee_repulsion_gain_);
        max_obstacle_acceleration_ =
            auto_declare<double>("max_obstacle_acceleration", max_obstacle_acceleration_);
        wait_for_conveyor_ = auto_declare<bool>("wait_for_conveyor", wait_for_conveyor_);
        null_space_stiffness_ =
            auto_declare<double>("null_space_stiffness", null_space_stiffness_);
        null_space_damping_ = auto_declare<double>("null_space_damping", null_space_damping_);
        if (!std::isfinite(null_space_stiffness_) || null_space_stiffness_ < 0.0 ||
            !std::isfinite(null_space_damping_) || null_space_damping_ < 0.0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Null-space gains must be non-negative");
            return CallbackReturn::ERROR;
        }

        if (!std::isfinite(marker_offset_z_) || marker_offset_z_ <= 0.0 ||
            !std::isfinite(marker_offset_y_) ||
            !std::isfinite(pat_contact_offset_) || pat_contact_offset_ <= 0.0 ||
            pat_contact_offset_ >= marker_offset_z_ ||
            !std::isfinite(pat_contact_force_) || pat_contact_force_ <= 0.0 ||
            !std::isfinite(pat_max_force_) || pat_max_force_ <= pat_contact_force_ ||
            pat_abort_samples_ < 1 || pats_per_cycle_ < 0 ||
            !std::isfinite(diagnostics_rate_) || diagnostics_rate_ < 0.0 ||
            !std::isfinite(obstacle_influence_distance_) ||
            obstacle_influence_distance_ <= 0.0 ||
            !std::isfinite(obstacle_repulsion_gain_) || obstacle_repulsion_gain_ < 0.0 ||
            !std::isfinite(obstacle_margin_) || obstacle_margin_ < 0.0 ||
            !std::isfinite(max_obstacle_torque_) || max_obstacle_torque_ <= 0.0 ||
            !std::isfinite(obstacle_ee_repulsion_gain_) || obstacle_ee_repulsion_gain_ < 0.0 ||
            !std::isfinite(max_obstacle_acceleration_) || max_obstacle_acceleration_ <= 0.0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Invalid visual servo or obstacle parameters");
            return CallbackReturn::ERROR;
        }
        if (patting_enabled_ &&
            (!visual_servo_enabled_ || marker_offset_z_ <= pat_contact_offset_)) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Patting requires visual servoing and a hover offset above the contact offset");
            return CallbackReturn::ERROR;
        }
    } 
    catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage (on_init) with message: %s \n", e.what());
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "Robot initialization done.");
    return CallbackReturn::SUCCESS;
}

CallbackReturn DirectForceController::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration started");

    // Get the robot description parameter (effort_fr3_arm.urdf.xacro parsed into one URDF as a string)
    // Due to AsyncParametersClient, this has to be in on_configure() method.
    auto parameters_client =
        std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "/robot_state_publisher");
    parameters_client->wait_for_service();
    auto future = parameters_client->get_parameters({"robot_description"});
    auto result = future.get();

    // Check if robot description was retrieved succesfully
    if (!result.empty()) {
        robot_description_ = result[0].value_to_string();
    }
    else {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
        return CallbackReturn::ERROR;
    }

    // Parse URDF string into URDF object
    urdf::Model urdf;
    if (!urdf.initString(robot_description_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse urdf file");
        return CallbackReturn::ERROR;
    }
    else {
        RCLCPP_INFO(get_node()->get_logger(), "Found robot_description");
    }

    // Construct a KDL tree object from the URDF
    if (!kdl_parser::treeFromUrdfModel(urdf, tree_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to construct a KDL tree.");
        return CallbackReturn::ERROR;
    }
    else {
        RCLCPP_INFO(get_node()->get_logger(), "Constructed a KDL tree.");
    }

    // Get the KDL chain from KDL tree (for KDL Solver objects)
    if (!tree_.getChain(root_link_, tip_link_, chain_)) {
        kdl_chain_error_print();

        return CallbackReturn::ERROR;
    }
    else {
        kdl_chain_success_print();
    }

    // Create a Solver instance
    solver_.reset(new Solver(chain_));

    if (visual_servo_enabled_) {
        if (!tree_.getChain(root_link_, camera_link_, camera_chain_)) {
            RCLCPP_ERROR(
                get_node()->get_logger(), "Failed to get camera chain from '%s' to '%s'",
                root_link_.c_str(), camera_link_.c_str());
            return CallbackReturn::ERROR;
        }
        if (camera_chain_.getNrOfJoints() != NUM_JOINTS) {
            RCLCPP_ERROR(
                get_node()->get_logger(), "Camera chain must contain the seven arm joints");
            return CallbackReturn::ERROR;
        }
        camera_solver_.reset(new Solver(camera_chain_));
        marker_pose_subscriber_ =
            get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/marker_pose", rclcpp::SystemDefaultsQoS(),
            std::bind(&DirectForceController::marker_pose_callback, this, std::placeholders::_1));
    }

    rt_obstacles_.writeFromNonRT(
        std::make_shared<std::vector<BoxObstacle>>());
    if (obstacle_avoidance_enabled_) {
        obstacle_marker_subscriber_ =
            get_node()->create_subscription<visualization_msgs::msg::MarkerArray>(
            "/markers", rclcpp::SystemDefaultsQoS(),
            std::bind(
                &DirectForceController::obstacle_marker_callback,
                this, std::placeholders::_1));
    }

    // Diagnostics for plotting; see config/plotjuggler_config.xml
    {
        auto node = get_node();
        const auto make = [&node](auto& publisher, const std::string& name) {
            using Message = typename std::decay_t<decltype(*publisher)>::ROSMessageType;
            publisher = std::make_unique<realtime_tools::RealtimePublisher<Message>>(
                node->create_publisher<Message>("~/" + name, rclcpp::SystemDefaultsQoS()));
        };
        make(force_measured_pub_, "force_measured");
        make(force_desired_pub_, "force_desired");
        make(pose_error_pub_, "pose_error");
        make(ee_position_pub_, "ee_position");
        make(target_position_pub_, "target_position");
        make(admittance_offset_pub_, "admittance_offset");
        make(pat_phase_pub_, "pat_phase");
        make(obstacle_clearance_pub_, "obstacle/clearance");
        make(obstacle_potential_pub_, "obstacle/tool_potential");
        make(obstacle_tool_acceleration_pub_, "obstacle/tool_acceleration");
        make(obstacle_link_torque_pub_, "obstacle/link_torque");
        // Latched so conveyor_driver.py sees the count even if it subscribes late
        cycles_completed_pub_ =
            std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Int32>>(
                node->create_publisher<std_msgs::msg::Int32>(
                    "~/cycles_completed", rclcpp::QoS(1).reliable().transient_local()));
    }

    conveyor_stopped_.store(false);
    if (wait_for_conveyor_) {
        // Latched by conveyor_driver.py once the box is past and the tag is reachable
        conveyor_stopped_subscriber_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            "/conveyor/stopped", rclcpp::QoS(1).reliable().transient_local(),
            [this](const std::shared_ptr<std_msgs::msg::Bool> msg) {
                if (msg->data && !conveyor_stopped_.exchange(true)) {
                    RCLCPP_INFO(get_node()->get_logger(),
                                "Conveyor stopped; the pat cycle may start");
                } else if (!msg->data) {
                    conveyor_stopped_.store(false);
                }
            });
    }

    // Create a subscription for the joint command
    goal_pose_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", rclcpp::SystemDefaultsQoS(), std::bind(&DirectForceController::goal_pose_callback,
        this, std::placeholders::_1));

    force_torque_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::WrenchStamped>(
        "sensor_joint/force_torque", rclcpp::SystemDefaultsQoS(),
        std::bind(&DirectForceController::force_torque_callback, this, std::placeholders::_1));

    // Parameter callback for using force measurement
    parameter_callback_handle_ = get_node()->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto& param : parameters) {
        if (param.get_name() == "use_force_measurement") {
            use_force_measurement_.store(param.as_bool());
            RCLCPP_INFO(get_node()->get_logger(), "use_force_measurement set to %s",
                        param.as_bool() ? "true" : "false");
        }
        }
        return result;
    });

    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration done.");
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
DirectForceController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : command_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

controller_interface::InterfaceConfiguration
DirectForceController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : state_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

CallbackReturn DirectForceController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
    updateJointStates();
    elapsed_time_ = 0.0;

    M_kdl_.resize(NUM_JOINTS);
    G_kdl_.resize(NUM_JOINTS);
    C_kdl_.resize(NUM_JOINTS);
    J_kdl_.resize(NUM_JOINTS);
    J_dot_kdl_.resize(NUM_JOINTS);
    q_kdl_.resize(NUM_JOINTS);
    q_dot_kdl_.resize(NUM_JOINTS);
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
    }
    q_posture_ = position_interface_vals_;
    if (solver_->computeFK(q_kdl_, x_kdl_) < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to compute initial end-effector pose");
        return CallbackReturn::ERROR;
    }
    visual_servo_orientation_ = KDL::Rotation::RotX(M_PI);
    if (visual_servo_enabled_) {
        q_camera_.resize(NUM_JOINTS);
        rt_marker_pose_buffer_.writeFromNonRT(
            std::make_shared<KDL::Frame>(KDL::Frame::Identity()));
        marker_detected_.store(false);
        marker_pose_generation_.store(0);
        marker_processed_generation_ = 0;
        marker_last_seen_ns_.store(0);
        marker_filter_reset_.store(false);
        marker_position_rejections_ = 0;
        last_marker_pose_ = KDL::Frame::Identity();
        has_last_marker_pose_ = false;
        visual_servo_target_position_ = x_kdl_.p;
        visual_servo_target_initialized_ = true;
        pat_phase_ = PatPhase::SEARCHING;
        pat_force_abort_ = false;
        pat_over_force_samples_ = 0;
        pat_count_ = 0;
        return_settled_time_ = 0.0;
        pat_phase_start_ = 0.0;
        pat_settled_time_ = 0.0;
        pat_contact_peak_force_ = 0.0;
        pat_contact_force_settled_time_ = 0.0;
        pat_current_offset_ = marker_offset_z_;
        pat_retreat_start_offset_ = marker_offset_z_;
    }

    // Force admittance: virtual mass Mt, stiffness KPt, damping KDt
    Mt_ = admittance_mass_ * Eigen::Matrix<double, 6, 6>::Identity();
    // Task-space inverse dynamics: unit mass, per-axis gains from p_gains/d_gains
    Md_.setIdentity();
    Kp_.setZero();
    Kd_.setZero();
    for (std::size_t i = 0; i < NUM_TASK; ++i) {
        Kp_(i, i) = p_gains_[i];
        Kd_(i, i) = d_gains_[i];
    }

    KPt_ = (admittance_frequency_ * admittance_frequency_) *
        Eigen::Matrix<double, 6, 6>::Identity();
    KDt_ = 2.0 * admittance_damping_ratio_ * (KPt_ * Mt_).cwiseSqrt();

    // Selection matrix picks the force-controlled task directions
    S_.setZero();
    for (std::size_t i = 0; i < NUM_TASK; ++i) {
        S_(i, i) = selection_matrix_[i];
    }

    // Patting sets h_d_ per phase; otherwise hold the configured force
    h_d_.setZero();
    if (!patting_enabled_) {
        for (std::size_t i = 0; i < NUM_TASK; ++i) {
            h_d_(i) = desired_force_[i];
        }
    }

    z_tilde_.setZero();
    z_dot_tilde_.setZero();

    // Initialize realtime buffer
    auto xd = std::make_shared<KDL::Frame>(x_kdl_);
    rt_goal_pose_buffer_.writeFromNonRT(xd);

    Vector6d h_e = Vector6d::Zero();
    auto h_e_ptr = std::make_shared<Vector6d>(h_e);
    rt_force_torque_.writeFromNonRT(h_e_ptr);
    h_e_old_ = Vector6d::Zero();

    return CallbackReturn::SUCCESS;
}

void DirectForceController::updateJointStates() {
    // Pre-check array size to avoid bounds checking in loop
    if (state_interfaces_.size() != state_interface_types_.size() * NUM_JOINTS) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid number of state interfaces");
        return;
    }

    // Get the current joint positions
    auto* interfaces = state_interfaces_.data();
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        // Access interfaces directly with pointer arithmetic
        const auto& position_interface = interfaces[2*i];
        const auto& velocity_interface = interfaces[2*i + 1];

        // Interface name comparison
        const auto& pos_name = position_interface.get_interface_name();
        if (pos_name != "position") {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected position interface, but got %s",
                         pos_name.c_str());
            return;
        }
        const auto& vel_name = velocity_interface.get_interface_name();
        if (vel_name != "velocity") {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected velocity interface, but got %s",
                         vel_name.c_str());
            return;
        }
        
        // Direct value assignment
        position_interface_vals_(i) = position_interface.get_value();
        velocity_interface_vals_(i) = velocity_interface.get_value();
    }
}

// Goal pose subscriber callback
void DirectForceController::goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg) {
    auto xd = std::make_shared<KDL::Frame>();

    xd->p = KDL::Vector(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    xd->M = KDL::Rotation::Quaternion(
        msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w);

    rt_goal_pose_buffer_.writeFromNonRT(xd);
}

// Force torque subscriber callback
void DirectForceController::force_torque_callback(const std::shared_ptr<geometry_msgs::msg::WrenchStamped> msg) {
    Vector6d h_e(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
                 msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
    auto h_e_ptr = std::make_shared<Vector6d>(h_e);
    rt_force_torque_.writeFromNonRT(h_e_ptr);
    force_torque_generation_.fetch_add(1, std::memory_order_release);
}

void DirectForceController::marker_pose_callback(
    const std::shared_ptr<std_msgs::msg::Float64MultiArray> msg) {
    if (msg->data.empty()) {
        return;
    }
    if (msg->data.size() != 12 ||
        !std::all_of(msg->data.begin(), msg->data.end(), [](double value) {
            return std::isfinite(value);
        })) {
        RCLCPP_WARN(get_node()->get_logger(), "Ignoring malformed ArUco marker pose");
        return;
    }

    auto T_cam_marker = std::make_shared<KDL::Frame>();
    T_cam_marker->M = KDL::Rotation(
        msg->data[0], msg->data[1], msg->data[2],
        msg->data[3], msg->data[4], msg->data[5],
        msg->data[6], msg->data[7], msg->data[8]);
    T_cam_marker->p = KDL::Vector(msg->data[9], msg->data[10], msg->data[11]);
    rt_marker_pose_buffer_.writeFromNonRT(T_cam_marker);
    const auto steady_now = std::chrono::steady_clock::now().time_since_epoch();
    const auto now_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(steady_now).count();
    const auto previous_seen_ns = marker_last_seen_ns_.exchange(now_ns);
    if (previous_seen_ns == 0 || now_ns - previous_seen_ns >= kMarkerTimeoutNs) {
        marker_filter_reset_.store(true);
    }
    marker_pose_generation_.fetch_add(1);

    if (!marker_detected_.exchange(true)) {
        RCLCPP_INFO(get_node()->get_logger(), "ArUco marker acquired; tracking above target");
    }
}

void DirectForceController::obstacle_marker_callback(
    const std::shared_ptr<visualization_msgs::msg::MarkerArray> msg) {
    // Every project_scene cube is an obstacle: id 2 rides the belt, id 3 is the
    // free box that can be dragged around in Gazebo.
    auto obstacles = std::make_shared<std::vector<BoxObstacle>>();
    for (const auto& marker : msg->markers) {
        if (marker.ns != "project_scene" ||
            marker.type != visualization_msgs::msg::Marker::CUBE ||
            marker.action != visualization_msgs::msg::Marker::ADD ||
            (marker.header.frame_id != "world" && marker.header.frame_id != root_link_)) {
            continue;
        }

        const auto& pose = marker.pose;
        const auto& scale = marker.scale;
        const double quaternion_norm = std::sqrt(
            pose.orientation.x * pose.orientation.x +
            pose.orientation.y * pose.orientation.y +
            pose.orientation.z * pose.orientation.z +
            pose.orientation.w * pose.orientation.w);
        if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
            !std::isfinite(pose.position.z) || !std::isfinite(scale.x) ||
            !std::isfinite(scale.y) || !std::isfinite(scale.z) ||
            scale.x <= 0.0 || scale.y <= 0.0 || scale.z <= 0.0 ||
            !std::isfinite(quaternion_norm) || quaternion_norm < 1e-9) {
            RCLCPP_WARN(get_node()->get_logger(), "Ignoring malformed obstacle marker");
            continue;
        }

        BoxObstacle obstacle;
        obstacle.center = KDL::Vector(
            pose.position.x, pose.position.y, pose.position.z);
        obstacle.half_size = KDL::Vector(scale.x * 0.5, scale.y * 0.5, scale.z * 0.5);
        obstacle.orientation = KDL::Rotation::Quaternion(
            pose.orientation.x / quaternion_norm,
            pose.orientation.y / quaternion_norm,
            pose.orientation.z / quaternion_norm,
            pose.orientation.w / quaternion_norm);
        obstacles->push_back(obstacle);
    }
    rt_obstacles_.writeFromNonRT(obstacles);
}

void DirectForceController::publish_diagnostics(
    const rclcpp::Time& time, const Eigen::Vector3d& obstacle_acceleration,
    double link_obstacle_torque) {
    // Real-time safe: each publisher is skipped if its non-RT thread is still busy
    if (diagnostics_rate_ <= 0.0 || !force_measured_pub_ ||
        (diagnostics_last_time_ >= 0.0 &&
         elapsed_time_ - diagnostics_last_time_ < 1.0 / diagnostics_rate_)) {
        return;
    }
    diagnostics_last_time_ = elapsed_time_;
    const std::string& frame = root_link_;
    const auto set_header = [&](auto& msg) {
        msg.header.stamp = time;
        msg.header.frame_id = frame;
    };
    const auto set_wrench = [&](auto& publisher, const Vector6d& wrench) {
        if (publisher->trylock()) {
            set_header(publisher->msg_);
            publisher->msg_.wrench.force.x = wrench(0);
            publisher->msg_.wrench.force.y = wrench(1);
            publisher->msg_.wrench.force.z = wrench(2);
            publisher->msg_.wrench.torque.x = wrench(3);
            publisher->msg_.wrench.torque.y = wrench(4);
            publisher->msg_.wrench.torque.z = wrench(5);
            publisher->unlockAndPublish();
        }
    };
    const auto set_point = [&](auto& publisher, const KDL::Vector& p) {
        if (publisher->trylock()) {
            set_header(publisher->msg_);
            publisher->msg_.point.x = p.x();
            publisher->msg_.point.y = p.y();
            publisher->msg_.point.z = p.z();
            publisher->unlockAndPublish();
        }
    };
    const auto set_vector = [&](auto& publisher, double x, double y, double z) {
        if (publisher->trylock()) {
            set_header(publisher->msg_);
            publisher->msg_.vector.x = x;
            publisher->msg_.vector.y = y;
            publisher->msg_.vector.z = z;
            publisher->unlockAndPublish();
        }
    };
    const auto set_value = [](auto& publisher, double value) {
        if (publisher->trylock()) {
            publisher->msg_.data = value;
            publisher->unlockAndPublish();
        }
    };

    // Base-frame force at the end effector, measured (filtered) and wanted. The
    // desired force is -pat_contact_force along z in CONTACT, otherwise zero.
    set_wrench(force_measured_pub_, h_e_);
    set_wrench(force_desired_pub_, h_d_);
    // Task-space error x_tilde (to the compliant reference Tg when force feedback is on)
    if (pose_error_pub_->trylock()) {
        set_header(pose_error_pub_->msg_);
        pose_error_pub_->msg_.twist.linear.x = x_tilde_(0);
        pose_error_pub_->msg_.twist.linear.y = x_tilde_(1);
        pose_error_pub_->msg_.twist.linear.z = x_tilde_(2);
        pose_error_pub_->msg_.twist.angular.x = x_tilde_(3);
        pose_error_pub_->msg_.twist.angular.y = x_tilde_(4);
        pose_error_pub_->msg_.twist.angular.z = x_tilde_(5);
        pose_error_pub_->unlockAndPublish();
    }
    set_point(ee_position_pub_, x_kdl_.p);
    set_point(target_position_pub_, xd_kdl_.p);
    set_vector(admittance_offset_pub_, z_tilde_(0), z_tilde_(1), z_tilde_(2));
    // 0 searching, 1 approaching, 2 waiting, 3 descending, 4 contact, 5 retreating,
    // 6 aborted, 7 returning to the start pose
    set_value(pat_phase_pub_, static_cast<double>(static_cast<int>(pat_phase_)));
    // Clearance to the inflated box (capped so "no obstacle" stays on the plot)
    set_value(obstacle_clearance_pub_, std::min(obstacle_min_distance_, 1.0));
    set_value(obstacle_potential_pub_, obstacle_potential_);
    set_vector(
        obstacle_tool_acceleration_pub_,
        obstacle_acceleration.x(), obstacle_acceleration.y(), obstacle_acceleration.z());
    set_value(obstacle_link_torque_pub_, link_obstacle_torque);
}

bool DirectForceController::compute_obstacle_repulsion(
    Vector7d& link_torque, Eigen::Vector3d& ee_acceleration) {
    // Potential field from the ex6 solution (PFEffortController), applied to box
    // obstacles. For a point p on the arm with squared distance D to the box surface
    // (box inflated by obstacle_margin_ to account for link thickness):
    //   K = k_rep * (1/D - 1/Q^2) / D^2,   tau = K * J_p^T * 2 d   (for D < Q^2)
    // where d is the vector from the closest box point to p and J_p is the point's
    // translational Jacobian. Each segment is sampled along its length and the closest
    // sample is used, so the forearm is covered and not only the joint origins.
    // For the end-effector segment (tool and wrist camera) the same field, with its
    // own gain, is returned as a task-space acceleration a = K * 2 d instead.
    link_torque.setZero();
    ee_acceleration.setZero();
    obstacle_min_distance_ = std::numeric_limits<double>::infinity();
    obstacle_potential_ = 0.0;
    const auto* obstacle_buffer = rt_obstacles_.readFromRT();
    if (obstacle_buffer == nullptr || !*obstacle_buffer) {
        return true;
    }

    const double Q2 = obstacle_influence_distance_ * obstacle_influence_distance_;
    constexpr double kMinSquaredDistance = 1e-4;  // 1 cm: bounds K inside the margin
    const unsigned int num_segments = chain_.getNrOfSegments();

    // The wrist camera sticks out beside the tool; treat it as part of the tool
    bool has_camera_point = false;
    KDL::Frame camera_pose;
    if (camera_solver_) {
        if (camera_solver_->computeFK(q_kdl_, camera_pose) < 0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed obstacle-avoidance camera FK");
            return false;
        }
        has_camera_point = true;
    }

    for (const auto& obstacle : **obstacle_buffer) {
        const KDL::Rotation world_to_obstacle = obstacle.orientation.Inverse();
        const KDL::Vector half_size(
            obstacle.half_size.x() + obstacle_margin_,
            obstacle.half_size.y() + obstacle_margin_,
            obstacle.half_size.z() + obstacle_margin_);

        // Note: KDL's JntToCart/JntToJac with segment number n give the frame/Jacobian at
        // the tip of the first n segments, so segment k ends at FK(k + 1).
        KDL::Frame first_pose;
        if (solver_->computeFK(q_kdl_, first_pose, 1) < 0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed obstacle-avoidance FK");
            return false;
        }
        KDL::Vector segment_start = first_pose.p;  // skip segment 0 (fixed table-to-link0)
        for (unsigned int segment = 1; segment < num_segments; ++segment) {
            KDL::Frame segment_pose;
            if (solver_->computeFK(q_kdl_, segment_pose, static_cast<int>(segment + 1)) < 0) {
                RCLCPP_ERROR(get_node()->get_logger(), "Failed obstacle-avoidance FK");
                return false;
            }

            const bool is_ee_segment = segment + 1 == num_segments;
            KDL::Vector segment_end = segment_pose.p;
            if (is_ee_segment) {
                // Extend past the flange to cover the force/torque sensor tool
                segment_end += segment_pose.M * KDL::Vector(0.0, 0.0, 0.09);
            }

            double closest_D = std::numeric_limits<double>::infinity();
            KDL::Vector closest_point;
            KDL::Vector closest_d;  // world-frame vector from box surface to the point
            const int num_samples = is_ee_segment && has_camera_point ? 10 : 9;
            for (int sample = 0; sample < num_samples; ++sample) {
                const double t = static_cast<double>(sample) / 8.0;
                const KDL::Vector point = sample == 9 ? camera_pose.p :
                    segment_start + (segment_end - segment_start) * t;
                const KDL::Vector point_local = world_to_obstacle * (point - obstacle.center);
                const KDL::Vector nearest_local(
                    std::clamp(point_local.x(), -half_size.x(), half_size.x()),
                    std::clamp(point_local.y(), -half_size.y(), half_size.y()),
                    std::clamp(point_local.z(), -half_size.z(), half_size.z()));
                KDL::Vector d_local = point_local - nearest_local;

                if (d_local.Norm() < 1e-6) {
                    // Inside the inflated box: push out through the nearest face
                    const double margins[] = {
                        half_size.x() - std::abs(point_local.x()),
                        half_size.y() - std::abs(point_local.y()),
                        half_size.z() - std::abs(point_local.z())};
                    const auto nearest_face = std::min_element(margins, margins + 3);
                    const int axis = static_cast<int>(std::distance(margins, nearest_face));
                    const double coordinates[] = {
                        point_local.x(), point_local.y(), point_local.z()};
                    const double sign = coordinates[axis] < 0.0 ? -1.0 : 1.0;
                    d_local = KDL::Vector(
                        axis == 0 ? sign * 0.01 : 0.0,
                        axis == 1 ? sign * 0.01 : 0.0,
                        axis == 2 ? sign * 0.01 : 0.0);
                }

                const double D = KDL::dot(d_local, d_local);
                if (D < closest_D) {
                    closest_D = D;
                    closest_point = point;
                    closest_d = obstacle.orientation * d_local;
                }
            }
            segment_start = segment_end;

            if (std::sqrt(closest_D) < obstacle_min_distance_) {
                obstacle_min_distance_ = std::sqrt(closest_D);
                obstacle_min_segment_ = segment;
            }
            if (closest_D >= Q2) {
                continue;
            }
            const double D = std::max(closest_D, kMinSquaredDistance);
            const Eigen::Vector3d gradient(
                2.0 * closest_d.x(), 2.0 * closest_d.y(), 2.0 * closest_d.z());
            if (is_ee_segment) {
                // Tool potential U = k/2 (1/D - 1/Q^2)^2; the push below is its gradient
                obstacle_potential_ += 0.5 * obstacle_ee_repulsion_gain_ *
                    (1.0 / D - 1.0 / Q2) * (1.0 / D - 1.0 / Q2);
                ee_acceleration +=
                    obstacle_ee_repulsion_gain_ * (1.0 / D - 1.0 / Q2) / (D * D) * gradient;
                continue;
            }
            const double K = obstacle_repulsion_gain_ * (1.0 / D - 1.0 / Q2) / (D * D);

            KDL::Jacobian jacobian(NUM_JOINTS);
            if (solver_->compute_jac(q_kdl_, jacobian, static_cast<int>(segment + 1)) < 0) {
                RCLCPP_ERROR(get_node()->get_logger(), "Failed obstacle-avoidance Jacobian");
                return false;
            }
            // Translational Jacobian of the sampled point (shifted from the segment frame)
            const KDL::Vector offset = closest_point - segment_pose.p;
            Eigen::Matrix3d offset_skew;
            offset_skew << 0.0, -offset.z(), offset.y(),
                offset.z(), 0.0, -offset.x(),
                -offset.y(), offset.x(), 0.0;
            const Eigen::Matrix<double, 3, NUM_JOINTS> point_jacobian =
                jacobian.data.topRows(3) - offset_skew * jacobian.data.bottomRows(3);

            link_torque += K * point_jacobian.transpose() * gradient;
        }
    }

    for (std::size_t joint = 0; joint < NUM_JOINTS; ++joint) {
        link_torque(joint) =
            std::clamp(link_torque(joint), -max_obstacle_torque_, max_obstacle_torque_);
    }
    const double acceleration_norm = ee_acceleration.norm();
    if (acceleration_norm > max_obstacle_acceleration_) {
        ee_acceleration *= max_obstacle_acceleration_ / acceleration_norm;
    }
    return true;
}

// Debug print functions to reduce clutter in controller code
void DirectForceController::kdl_chain_error_print() {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Failed to get KDL chain from tree: ");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  " << root_link_ << " --> " << tip_link_);
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  Tree has " << tree_.getNrOfJoints() << " joints");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  Tree has " << tree_.getNrOfSegments() << " segments");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  The segments are:");

    KDL::SegmentMap segment_map = tree_.getSegments();
    KDL::SegmentMap::iterator it;

    for (it = segment_map.begin(); it != segment_map.end(); it++) {
        RCLCPP_ERROR(get_node()->get_logger(), "    %s", std::string((*it).first).c_str());
    }
}

void DirectForceController::kdl_chain_success_print() {
    RCLCPP_INFO(get_node()->get_logger(), "Got kdl chain");

    // debug: print kdl tree and kdl chain
    RCLCPP_INFO(get_node()->get_logger(), "  %s --> %s", root_link_.c_str(), tip_link_.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "  Tree has %d joints", tree_.getNrOfJoints());
    RCLCPP_INFO(get_node()->get_logger(), "  Tree has %d segments", tree_.getNrOfSegments());
    RCLCPP_INFO(get_node()->get_logger(), "  The kdl_tree_ segments are:");

    // Print the segments of the KDL tree
    KDL::SegmentMap segment_map = tree_.getSegments();
    KDL::SegmentMap::iterator it;
    for (it = segment_map.begin(); it != segment_map.end(); it++)
    {
    RCLCPP_INFO(get_node()->get_logger(), "    %s", std::string((*it).first).c_str());
    }
    RCLCPP_INFO(get_node()->get_logger(), "  Chain has %d joints", chain_.getNrOfJoints());
    RCLCPP_INFO(get_node()->get_logger(), "  Chain has %d segments", chain_.getNrOfSegments());
    RCLCPP_INFO(get_node()->get_logger(), "  The kdl_chain_ segments are:");
    for (unsigned int i = 0; i < chain_.getNrOfSegments(); i++) {
        const KDL::Segment& segment = chain_.getSegment(i);
        RCLCPP_INFO(get_node()->get_logger(), "    %s", segment.getName().c_str());
    }
}

}  // namespace project
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(project::DirectForceController,
                       controller_interface::ControllerInterface)