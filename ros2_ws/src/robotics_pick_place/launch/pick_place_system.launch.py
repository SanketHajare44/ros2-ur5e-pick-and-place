import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    workspace = "/workspace"
    python_path = (
        "/workspace/src:"
        "/workspace/ros2_ws/src/robotics_pick_place:"
        "/workspace/ros2_ws/src/robotics_vision"
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ur_simulation_gz"),
                "launch",
                "ur_sim_control.launch.py",
            ])
        ),
        launch_arguments={
            "ur_type": "ur5e",
            "gazebo_gui": "false",
            "launch_rviz": "false",
            "activate_joint_controller": "true",
            "initial_joint_controller": "joint_trajectory_controller",
            "safety_limits": "true",
        }.items(),
    )

    moveit = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        PathJoinSubstitution([
            FindPackageShare("ur_moveit_config"),
            "launch",
            "ur_moveit.launch.py",
        ])
    ),
    launch_arguments={
        "ur_type": LaunchConfiguration("ur_type"),
        "use_sim_time": LaunchConfiguration("use_sim_time"),
        "launch_rviz": LaunchConfiguration("launch_rviz"),
        "launch_servo": LaunchConfiguration("launch_servo"),
        "publish_robot_description_semantic": LaunchConfiguration("publish_robot_description_semantic"),
        "warehouse_sqlite_path": LaunchConfiguration("warehouse_sqlite_path"),
    }.items(),
    )

    camera_tf = Node(
        package="robotics_vision",
        executable="camera_tf_broadcaster",
        output="screen",
    )

    vision = Node(
        package="robotics_vision",
        executable="vision_publisher",
        output="screen",
    )

    transformer = Node(
        package="robotics_vision",
        executable="detection_transformer",
        output="screen",
    )

    gripper = ExecuteProcess(
        cmd=[
            "python3",
            "/workspace/src/robotics_application/gripper/gripper_iodd_node.py",
        ],
        cwd=workspace,
        additional_env={"PYTHONPATH": python_path},
        output="screen",
    )

    orchestrator = Node(
        package="robotics_pick_place",
        executable="pick_place",
        output="screen",
        parameters=[{
            "mqtt_host": "localhost",
            "mqtt_port": 1883,
            "min_confidence": 0.80,
            "status_timeout": 2.0,
            "max_reach": 0.85,
            "approach_offset": 0.10,
            "auto_start": True,
        }],
    )

    return LaunchDescription([
        SetEnvironmentVariable("PYTHONPATH", python_path + ":" + os.environ.get("PYTHONPATH", "")),
        DeclareLaunchArgument("ur_type", default_value="ur5e"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="false"),
        DeclareLaunchArgument("launch_servo", default_value="false"),
        DeclareLaunchArgument("publish_robot_description_semantic", default_value="true"),
        DeclareLaunchArgument("warehouse_sqlite_path", default_value="/root/.ros/warehouse_ros.sqlite"),
        simulation,
        moveit,
        TimerAction(period=8.0, actions=[camera_tf]),
        TimerAction(period=15.0, actions=[vision, transformer, gripper]),
        TimerAction(period=25.0, actions=[orchestrator]),
    ])