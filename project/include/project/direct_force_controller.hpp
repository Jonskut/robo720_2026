#ifndef ROBO720_2026_PROJECT__DIRECT_FORCE_CONTROLLER_HPP_
#define ROBO720_2026_PROJECT__DIRECT_FORCE_CONTROLLER_HPP_

#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <atomic>
#include <limits>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <urdf/model.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <Eigen/Dense>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntspaceinertiamatrix.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace project {

class DirectForceController : public controller_interface::ControllerInterface {
    public:
        // Controller interface
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;
        controller_interface::return_type update(
            const rclcpp::Time& time, const rclcpp::Duration& period) override;
        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    private:
        enum class PatPhase {
            SEARCHING,
            APPROACHING,
            WAITING,
            DESCENDING,
            CONTACT,
            RETREATING,
            ABORTED,
            RETURNING  // after pats_per_cycle pats: back to the start pose
        };

        struct BoxObstacle {
            KDL::Vector center;
            KDL::Vector half_size;
            KDL::Rotation orientation;
        };

        // Non-RT (realtime) subscriber
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_subscriber_;
        rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr force_torque_subscriber_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr marker_pose_subscriber_;
        rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr obstacle_marker_subscriber_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr conveyor_stopped_subscriber_;
        
        // Diagnostics for plotting (PlotJuggler / rqt_plot), published from update()
        template <typename T>
        using RtPublisher = std::unique_ptr<realtime_tools::RealtimePublisher<T>>;
        RtPublisher<geometry_msgs::msg::WrenchStamped> force_measured_pub_;
        RtPublisher<geometry_msgs::msg::WrenchStamped> force_desired_pub_;
        RtPublisher<geometry_msgs::msg::TwistStamped> pose_error_pub_;
        RtPublisher<geometry_msgs::msg::PointStamped> ee_position_pub_;
        RtPublisher<geometry_msgs::msg::PointStamped> target_position_pub_;
        RtPublisher<geometry_msgs::msg::Vector3Stamped> admittance_offset_pub_;
        RtPublisher<std_msgs::msg::Float64> pat_phase_pub_;
        // Latched count of finished pat cycles; conveyor_driver.py restarts the belt on it
        RtPublisher<std_msgs::msg::Int32> cycles_completed_pub_;
        RtPublisher<std_msgs::msg::Float64> obstacle_clearance_pub_;
        RtPublisher<std_msgs::msg::Float64> obstacle_potential_pub_;
        RtPublisher<geometry_msgs::msg::Vector3Stamped> obstacle_tool_acceleration_pub_;
        RtPublisher<std_msgs::msg::Float64> obstacle_link_torque_pub_;
        double diagnostics_rate_{100.0};  // Hz, 0 disables
        double diagnostics_last_time_{-1.0};
        void publish_diagnostics(
            const rclcpp::Time& time, const Eigen::Vector3d& obstacle_acceleration,
            double link_obstacle_torque);

        // Buffer for RT update() loop (store a shared_ptr instead of the message itself -> less copying)
        realtime_tools::RealtimeBuffer<std::shared_ptr<KDL::Frame>> rt_goal_pose_buffer_;
        realtime_tools::RealtimeBuffer<std::shared_ptr<Vector6d>> rt_force_torque_;
        realtime_tools::RealtimeBuffer<std::shared_ptr<KDL::Frame>> rt_marker_pose_buffer_;
        realtime_tools::RealtimeBuffer<std::shared_ptr<std::vector<BoxObstacle>>> rt_obstacles_;

        std::string robot_description_;
        std::vector<std::string> command_interface_types_;
        std::vector<std::string> state_interface_types_;

        Vector7d position_interface_vals_;
        Vector7d velocity_interface_vals_;
        
        std::vector<std::string> joint_names_;
        std::string root_link_;
        std::string tip_link_;

        KDL::Tree tree_;
        KDL::Chain chain_;
        std::unique_ptr<Solver> solver_;
        KDL::Chain camera_chain_;
        std::unique_ptr<Solver> camera_solver_;
        KDL::JntArray q_camera_;
        KDL::Frame T_base_camera_;

        // Eigen variables
        Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS> M_;
        Vector7d G_;
        Vector7d C_;
        Eigen::Matrix<double, NUM_TASK, NUM_JOINTS> J_;
        Eigen::Matrix<double, NUM_JOINTS, NUM_TASK> J_pinv_;
        Eigen::Matrix<double, NUM_TASK, NUM_JOINTS> J_dot_;
        Vector7d q_;
        Vector7d q_dot_;
        Vector6d h_e_;  // external measured forces and torques
        Vector6d h_e_old_;  // for low-pass filtering
        Vector7d tau_; // torque command
        Vector7d tau_pos_;
        Vector7d tau_null_;
        Vector7d q_posture_ = Vector7d::Zero();  // null-space posture reference (joints at activation)
        double null_space_stiffness_{5.0};       // [Nm/rad]
        double null_space_damping_{0.75};        // [Nm s/rad]

        // KDL variables
        KDL::JntSpaceInertiaMatrix M_kdl_;
        KDL::JntArray G_kdl_;
        KDL::JntArray C_kdl_;
        KDL::Jacobian J_kdl_;
        KDL::Jacobian J_dot_kdl_;
        KDL::JntArray q_kdl_;
        KDL::JntArray q_dot_kdl_;
        KDL::Frame x_kdl_;
        KDL::Frame xd_kdl_;
        KDL::Twist xe_kdl_;

        double elapsed_time_{0.0};

        Vector6d z_tilde_ = Vector6d::Zero();
        Vector6d z_dot_tilde_ = Vector6d::Zero();
        Vector7d u_;
        Vector6d h_d_ = Vector6d::Zero();

        Eigen::Matrix<double,6,6> Mt_;
        Eigen::Matrix<double,6,6> Md_;
        Eigen::Matrix<double,6,6> Kp_;
        Eigen::Matrix<double,6,6> Kd_;
        Eigen::Matrix<double,6,6> KPt_;  // task-space stiffness for the force-error admittance
        Eigen::Matrix<double,6,6> KDt_;  // task-space damping for the force-error admittance
        Eigen::Matrix<double, 6, 6> S_;

        // Gains, read from controllers.yaml in on_init()
        std::vector<double> p_gains_{80.0, 80.0, 80.0, 40.0, 40.0, 40.0};  // task-space stiffness (as in ex7)
        std::vector<double> d_gains_{14.0, 14.0, 14.0, 10.0, 10.0, 10.0};  // task-space damping (as in ex7)
        double admittance_mass_{2.0};         // force-admittance virtual mass
        double admittance_frequency_{3.0};    // force-admittance natural frequency [rad/s]
        double admittance_damping_ratio_{0.8};
        std::vector<double> selection_matrix_{0.0, 0.0, 1.0, 0.0, 0.0, 0.0};
        std::vector<double> desired_force_{0.0, 0.0, 5.0, 0.0, 0.0, 0.0};  // used when patting is disabled

        Vector6d x_dot_tilde_;
        Vector6d x_dot_;
        Vector6d x_tilde_;

        KDL::Frame Tg_;

        // For writing the parameter on non-RT thread and reading it in RT update() loop
        std::atomic<bool> use_force_measurement_{true};
        std::atomic<bool> marker_detected_{false};
        // The pat cycle starts only after the conveyor has stopped (/conveyor/stopped)
        bool wait_for_conveyor_{true};
        std::atomic<bool> conveyor_stopped_{false};
        std::atomic<std::uint64_t> marker_pose_generation_{0};
        std::uint64_t marker_processed_generation_{0};
        rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;

        std::string camera_link_;
        bool visual_servo_enabled_{false};
        bool obstacle_avoidance_enabled_{false};
        bool patting_enabled_{false};
        double marker_offset_z_{0.25};
        double marker_offset_y_{-0.1};
        double pat_contact_offset_{0.12};
        double pat_contact_force_{10.0};
        double pat_max_force_{12.0};
        int pat_abort_samples_{3};  // consecutive F/T readings above pat_max_force to abort
        int pat_over_force_samples_{0};
        int pats_per_cycle_{5};          // pats before returning to the start pose, 0 = never
        int pat_count_{0};               // pats in the current cycle
        int cycles_completed_{0};
        bool cycles_completed_pending_{false};  // publish retried until trylock succeeds
        double return_settled_time_{0.0};
        std::atomic<std::uint64_t> force_torque_generation_{0};
        std::uint64_t force_torque_processed_generation_{0};
        double pat_force_tolerance_{1.0};
        double pat_force_hold_duration_{0.5};
        double pat_contact_timeout_{40.0};
        double pat_descend_duration_{4.0};
        double pat_retreat_duration_{2.0};
        double pat_contact_speed_{0.03};        // max compliant z speed in contact [m/s]
        double pat_target_speed_{0.5};          // target speed limit while patting [m/s]
        // ex6 potential field: K = k_rep * (1/D - 1/Q^2) / D^2, D = squared distance
        double obstacle_influence_distance_{0.20};  // Q [m]
        double obstacle_repulsion_gain_{1e-5};      // k_rep
        double obstacle_margin_{0.06};              // link radius added to the box [m]
        double max_obstacle_torque_{10.0};          // per-joint clamp [Nm]
        double obstacle_ee_repulsion_gain_{7e-7};   // k_rep for the tool (task space)
        double max_obstacle_acceleration_{30.0};    // tool repulsion clamp [m/s^2]
        double obstacle_min_distance_{std::numeric_limits<double>::infinity()};
        double obstacle_potential_{0.0};  // largest ex6 potential U = k/2 (1/D - 1/Q^2)^2
        unsigned int obstacle_min_segment_{0};  // chain segment closest to the obstacle
        double obstacle_log_time_{0.0};
        KDL::Frame last_marker_pose_;
        KDL::Rotation visual_servo_orientation_;
        KDL::Vector visual_servo_target_position_;
        bool visual_servo_target_initialized_{false};
        bool has_last_marker_pose_{false};
        std::size_t marker_position_rejections_{0};
        std::atomic<std::int64_t> marker_last_seen_ns_{0};
        std::atomic<bool> marker_filter_reset_{false};
        PatPhase pat_phase_{PatPhase::SEARCHING};
        bool pat_force_abort_{false};
        double pat_phase_start_{0.0};
        double pat_settled_time_{0.0};
        double pat_contact_peak_force_{0.0};
        double pat_contact_force_settled_time_{0.0};
        double pat_current_offset_{0.25};
        double pat_retreat_start_offset_{0.25};

        // Subscriber callbacks
        void goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg);
        void force_torque_callback(const std::shared_ptr<geometry_msgs::msg::WrenchStamped> msg);
        void marker_pose_callback(const std::shared_ptr<std_msgs::msg::Float64MultiArray> msg);
        void obstacle_marker_callback(
            const std::shared_ptr<visualization_msgs::msg::MarkerArray> msg);
        // Repulsion torques on the arm links (applied through the null space) and on the
        // end-effector segment (applied directly). Returns false on a kinematics failure.
        bool compute_obstacle_repulsion(Vector7d& link_torque, Eigen::Vector3d& ee_acceleration);

        // Read joint states from the hardware state interface
        void updateJointStates();

        // Debug print functions to reduce clutter in the controller code
        void kdl_chain_error_print();
        void kdl_chain_success_print();
};

}  // namespace project

#endif  // ROBO720_2026_PROJECT__DIRECT_FORCE_CONTROLLER_HPP_