"""packing_executor 실행.
  ros2 launch packing_motion executor.launch.py dry_run:=true
  ros2 launch packing_motion executor.launch.py dry_run:=false gripper_mock:=true   # 가상 로봇 실제 궤적
인자를 비우면 config 파일 값을 씁니다."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("packing_motion"), "config", "packing.yaml")
    args = [
        DeclareLaunchArgument("config", default_value=default_config, description="packing.yaml path"),
        DeclareLaunchArgument("dry_run", default_value="", description="true | false | '' (config)"),
        DeclareLaunchArgument("backend", default_value="", description="moveit | drl | '' (config)"),
        DeclareLaunchArgument("gripper_mock", default_value="", description="true | false | '' (config)"),
    ]
    node = Node(
        package="packing_motion",
        executable="executor_node",
        name="packing_executor",
        output="screen",
        parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=str) for name in ("config", "dry_run", "backend", "gripper_mock")}],
    )
    return LaunchDescription(args + [node])
