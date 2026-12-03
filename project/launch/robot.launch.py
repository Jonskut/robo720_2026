import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    project_models = PathJoinSubstitution(
        [FindPackageShare("project"), "model"]
    )
    set_model_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            project_models,
            ":",
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
        ],
    )

    controller_config = PathJoinSubstitution(
        [FindPackageShare("project"), "config", "controllers.yaml"]
    )
    initial_positions = PathJoinSubstitution(
        [FindPackageShare("project"), "config", "initial_positions.yaml"]
    )
    # Project-local robot description: the shared franka_description xacro has a
    # fixed camera, so the project keeps its own copy with camera arguments.
    robot_description = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("project"), "urdf", "project_fr3.urdf.xacro"]
            ),
            " ",
            "sim_ignition:=true",
            " ",
            "simulation_controllers:=",
            controller_config,
            " ",
            "end_effector:=ft_sensor",
            " ",
            "effort_commands:=true",
            " ",
            "camera:=true",
            " ",
            "camera_fov:=2.094",
            " ",
            "camera_image_width:=960",
            " ",
            "camera_image_height:=720",
            " ",
            "camera_xyz:='0 -0.12 0.09'",
            " ",
            "initial_positions_file:=",
            initial_positions,
        ]
    )

    world_file = os.path.join(
        get_package_share_directory("project"), "world", "project_world.sdf"
    )
    gazebo_gui_config = os.path.join(
        get_package_share_directory("project"), "config", "gazebo_gui.config"
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("project"), "config", "config.rviz"]
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[
            {
                "use_sim_time": True,
                "robot_description": ParameterValue(
                    robot_description, value_type=str
                ),
            }
        ],
        remappings=[("robot_description", "robot_description")],
    )
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )
    direct_force_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "direct_force_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string",
            robot_description,
            "-name",
            "fr3_arm",
            "-allow_renaming",
            "true",
        ],
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        # gazebo_gui.config starts the 3D view at the same angle as RViz
        launch_arguments={
            "gz_args": f" -r -v 1 {world_file} --gui-config {gazebo_gui_config}"
        }.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/camera/image@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
            "/world/project_world/pose/info@tf2_msgs/msg/TFMessage@ignition.msgs.Pose_V",
            "/model/conveyor/joint/belt_slider/cmd_pos@std_msgs/msg/Float64@ignition.msgs.Double",
            "/sensor_joint/force_torque@geometry_msgs/msg/WrenchStamped@ignition.msgs.Wrench",
        ],
    )
    aruco_detector = Node(
        package="project",
        executable="pose_estimate.py",
        output="screen",
        parameters=[
            {
                "image_topic": "/camera/image",
                "camera_info_topic": "/camera/camera_info",
                "dictionary": "DICT_4X4_50",
                "marker_id": 0,
                "marker_length_m": 0.1071,
                # The OpenCV preview window can crash on X11 (MIT-SHM BadAccess)
                "show_image": False,
            }
        ],
    )
    # Moves the box and head along the belt; stops once the box is past the
    # hover spot and the tag is reachable, then latches /conveyor/stopped
    conveyor_driver = Node(
        package="project",
        executable="conveyor_driver.py",
        output="screen",
    )
    scene_tf_bridge = Node(
        package="project",
        executable="scene_tf_bridge.py",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    # PlotJuggler with the diagnostics layout (config/plotjuggler_config.xml), as in
    # ex2/ex3/ex7. Disable with plotjuggler:=false. Answer Yes to "Start
    # Streaming?": that starts the ROS2 subscriber with the layout's topics and
    # keeps the layout's curves (PlotJuggler 3.17 has no flag to skip the prompt;
    # --start_streamer only preselects the plugin). It is launched once the
    # controller spawner has finished, so the topics already exist when it
    # subscribes.
    plotjuggler_arg = DeclareLaunchArgument(
        "plotjuggler",
        default_value="true",
        description="Plot the controller diagnostics (/direct_force_controller/...)",
    )
    plotjuggler = Node(
        package="plotjuggler",
        executable="plotjuggler",
        output="screen",
        arguments=[
            "-l",
            PathJoinSubstitution(
                [FindPackageShare("project"), "config", "plotjuggler_config.xml"]),
            "--nosplash",
            "--buffer_size",
            "30",  # seconds of live history
        ],
        condition=IfCondition(LaunchConfiguration("plotjuggler")),
    )

    return LaunchDescription(
        [
            plotjuggler_arg,
            set_model_path,
            robot_state_publisher,
            joint_state_spawner,
            direct_force_controller_spawner,
            spawn_robot,
            gazebo,
            bridge,
            conveyor_driver,
            scene_tf_bridge,
            aruco_detector,
            rviz,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=direct_force_controller_spawner,
                    on_exit=[plotjuggler],
                )
            ),
        ]
    )
