"""packing_motion 전용 RViz: 로봇·봉투·놓은 상품(PlanningScene, /dsr01), 계획 경로, /packing_markers.
  ros2 launch packing_motion view.launch.py            (model:=m0609)
dsr_bringup2 MoveIt 런치가 띄우는 RViz는 name:=dsr01이어도 네임스페이스가 비어 있는 설정을 써서
/dsr01의 Planning Scene·계획 경로가 보이지 않으므로 이 창을 쓰세요."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def rviz(context):
    model = LaunchConfiguration("model").perform(context)
    config = (MoveItConfigsBuilder(model, "robot_description", f"dsr_moveit_config_{model}")
              .robot_description(file_path=f"config/{model}.urdf.xacro")
              .robot_description_semantic(file_path="config/dsr.srdf.xacro", mappings={"gripper": "none"})
              .to_moveit_configs())
    return [Node(package="rviz2", executable="rviz2", name="packing_rviz", output="log",
                 arguments=["-d", os.path.join(get_package_share_directory("packing_motion"), "rviz", "packing.rviz")],
                 parameters=[config.robot_description, config.robot_description_semantic,
                             config.robot_description_kinematics])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("model", default_value="m0609"), OpaqueFunction(function=rviz)])
