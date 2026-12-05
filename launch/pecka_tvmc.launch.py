"""
Usage:
  ros2 launch pecka_tvmc pecka_tvmc.launch.py
  ros2 launch pecka_tvmc pecka_tvmc.launch.py imu_topic:=/xsens/imu/data
  ros2 launch pecka_tvmc pecka_tvmc.launch.py use_composition:=false

Launch arguments:
  imu_topic              topic from xsens_mti_driver   (default: /imu/data)
  config_path            thruster JSON config path      (default: pkg default)
  control_loop_hz        PID loop rate                  (default: 100.0)
  imu_timeout_sec        IMU watchdog timeout           (default: 0.5)
  setpoint_timeout_sec   setpoint watchdog timeout      (default: 2.0)
  use_composition        single-process container       (default: true)
  log_level              rclcpp log level               (default: info)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("pecka_tvmc")

    args = [
        DeclareLaunchArgument("imu_topic",
            default_value="/imu/data",
            description="Xsens MTi-610 IMU topic (sensor_msgs/Imu)"),
        DeclareLaunchArgument("config_path",
            default_value=PathJoinSubstitution([pkg, "config", "config.json"]),
            description="Absolute path to thruster config JSON"),
        DeclareLaunchArgument("pid_params",
            default_value=PathJoinSubstitution([pkg, "config", "pid_params.yaml"]),
            description="Path to PID parameter YAML"),
        DeclareLaunchArgument("imu_params",
            default_value=PathJoinSubstitution([pkg, "config", "imu_params.yaml"]),
            description="Path to IMU bridge parameter YAML"),
        DeclareLaunchArgument("control_loop_hz",
            default_value="100.0",
            description="Control loop frequency in Hz"),
        DeclareLaunchArgument("imu_timeout_sec",
            default_value="0.5",
            description="IMU watchdog timeout (s) before safe state"),
        DeclareLaunchArgument("setpoint_timeout_sec",
            default_value="2.0",
            description="Setpoint watchdog timeout (s) before safe state"),
        DeclareLaunchArgument("use_composition",
            default_value="true",
            description="Run all nodes in one process (lower latency)"),
        DeclareLaunchArgument("use_sim_time",
            default_value="false",
            description="Use /clock simulation time"),
        DeclareLaunchArgument("log_level",
            default_value="info",
            description="Log level: debug | info | warn | error"),
    ]

    imu_topic            = LaunchConfiguration("imu_topic")
    config_path          = LaunchConfiguration("config_path")
    pid_params           = LaunchConfiguration("pid_params")
    imu_params           = LaunchConfiguration("imu_params")
    control_loop_hz      = LaunchConfiguration("control_loop_hz")
    imu_timeout_sec      = LaunchConfiguration("imu_timeout_sec")
    setpoint_timeout_sec = LaunchConfiguration("setpoint_timeout_sec")
    use_composition      = LaunchConfiguration("use_composition")
    use_sim_time         = LaunchConfiguration("use_sim_time")
    log_level            = LaunchConfiguration("log_level")

    imu_bridge = ComposableNode(
        package="pecka_tvmc",
        plugin="pecka_tvmc::ImuBridgeNode",
        name="imu_bridge",
        parameters=[imu_params, {"imu_topic": imu_topic, "use_sim_time": use_sim_time}],
        extra_arguments=[{"use_intra_process_comms": True}],
    )

    motion_controller = ComposableNode(
        package="pecka_tvmc",
        plugin="pecka_tvmc::MotionControllerNode",
        name="motion_controller",
        parameters=[
            pid_params,
            {
                "config_path":           config_path,
                "control_loop_hz":       control_loop_hz,
                "imu_timeout_sec":       imu_timeout_sec,
                "setpoint_timeout_sec":  setpoint_timeout_sec,
                "imu_topic":             imu_topic,
                "use_sim_time":          use_sim_time,
            },
        ],
        extra_arguments=[{"use_intra_process_comms": True}],
    )

    pwm_bridge = ComposableNode(
        package="pecka_tvmc",
        plugin="pecka_tvmc::PwmBridgeNode",
        name="pwm_bridge",
        parameters=[{"config_path": config_path, "use_sim_time": use_sim_time}],
        extra_arguments=[{"use_intra_process_comms": True}],
    )

    container = ComposableNodeContainer(
        name="pecka_tvmc_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[imu_bridge, motion_controller, pwm_bridge],
        condition=IfCondition(use_composition),
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
    )

    imu_bridge_node = Node(
        package="pecka_tvmc", executable="imu_bridge_node",
        name="imu_bridge",
        parameters=[imu_params, {"imu_topic": imu_topic, "use_sim_time": use_sim_time}],
        arguments=["--ros-args", "--log-level", log_level],
        condition=UnlessCondition(use_composition),
        output="screen",
    )
    motion_controller_node = Node(
        package="pecka_tvmc", executable="motion_controller_node",
        name="motion_controller",
        parameters=[
            pid_params,
            {
                "config_path":           config_path,
                "control_loop_hz":       control_loop_hz,
                "imu_timeout_sec":       imu_timeout_sec,
                "setpoint_timeout_sec":  setpoint_timeout_sec,
                "imu_topic":             imu_topic,
                "use_sim_time":          use_sim_time,
            },
        ],
        arguments=["--ros-args", "--log-level", log_level],
        condition=UnlessCondition(use_composition),
        output="screen",
    )
    pwm_bridge_node = Node(
        package="pecka_tvmc", executable="pwm_bridge_node",
        name="pwm_bridge",
        parameters=[{"config_path": config_path, "use_sim_time": use_sim_time}],
        arguments=["--ros-args", "--log-level", log_level],
        condition=UnlessCondition(use_composition),
        output="screen",
    )

    return LaunchDescription([
        *args,
        LogInfo(msg="[pecka_tvmc] Launching AUV motion control stack…"),
        container,
        imu_bridge_node,
        motion_controller_node,
        pwm_bridge_node,
    ])
