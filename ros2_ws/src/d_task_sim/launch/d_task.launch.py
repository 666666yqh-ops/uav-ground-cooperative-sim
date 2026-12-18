"""仅启动 d_task_node 的 ROS 2 launch 文件（Gazebo 与 PX4 已由 run_sim.sh 启动时使用）。

完整一键启动请优先使用：
    bash ros2_ws/src/d_task_sim/scripts/run_sim.sh throw
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="throw", description="throw | land"),
        DeclareLaunchArgument("auto_start", default_value="false"),
        DeclareLaunchArgument("web_port", default_value="8765"),
        DeclareLaunchArgument("perception", default_value="camera"),
        Node(
            package="d_task_sim",
            executable="d_task_node",
            name="d_task_node",
            output="screen",
            parameters=[{
                "task": LaunchConfiguration("task"),
                "auto_start": ParameterValue(LaunchConfiguration("auto_start"), value_type=bool),
                "web_port": ParameterValue(LaunchConfiguration("web_port"), value_type=int),
                "perception": LaunchConfiguration("perception"),
            }],
        ),
    ])
