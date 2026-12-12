"""Go2 한 대 + 라이다 + Nav2 (지도에 없는 잔해를 피해 목표까지). Isaac 브리지와 같이 쓴다.

    ros2 launch <저장소>/src/ares_planning/launch/nav2_go2.launch.py ns:=robot1

액션 /<ns>/navigate (nav2_msgs/NavigateToPose), 토픽 /<ns>/goal_pose 도 받는다.
path_planner (multi_robot_demo.launch.py) 도 같은 이름 /<ns>/navigate 를 쓰므로 같은 로봇에 둘을 함께 띄우지 말 것.
위치: 브리지 odom 이 이미 map (Isaac 월드) 좌표라 map → <ns>/odom 은 항등 고정 변환 (AMCL 없음).
시계: 브리지의 /clock (use_sim_time true). 속도 명령은 controller_server 가 /<ns>/cmd_vel 로 바로 낸다 (velocity_smoother 없음).
"""
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "config")


def _setup(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns, map_yaml = lc("ns"), os.path.abspath(os.path.expanduser(lc("map")))
    params = os.path.expanduser(lc("params")) or os.path.join(CONFIG, "nav2_robot1.yaml")
    for path in (map_yaml, params):
        if not os.path.isfile(path):
            raise RuntimeError(f"파일이 없습니다: {path}")
    with open(params, encoding="utf-8") as fh:
        text = fh.read().replace("{ns}", ns).replace("{bt_xml}", os.path.join(CONFIG, "nav2_go2_bt.xml"))
    tmp = tempfile.NamedTemporaryFile("w", prefix=f"nav2_{ns}_", suffix=".yaml", delete=False, encoding="utf-8")
    with tmp:
        yaml.dump({ns: yaml.safe_load(text)}, tmp, Dumper=_NoAlias, allow_unicode=True)
    sim = {"use_sim_time": True}
    # 액션 이름 바꾸기: 액션 하나는 서비스 3개 + 토픽 2개
    act = [(f"navigate_to_pose/_action/{k}", f"navigate/_action/{k}")
           for k in ("send_goal", "cancel_goal", "get_result", "feedback", "status")]
    names = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    out = [LogInfo(msg=f"[nav2_go2] /{ns} 지도={map_yaml} 설정={params} → {tmp.name}")]
    if lc("start_map").lower() in ("1", "true"):
        out += [Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                     parameters=[{**sim, "yaml_filename": map_yaml, "topic_name": "map", "frame_id": "map"}]),
                Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_map",
                     output="screen", parameters=[{**sim, "autostart": True, "node_names": ["map_server"]}]),
                Node(package="tf2_ros", executable="static_transform_publisher", name=f"map_to_{ns}_odom",
                     arguments=["--frame-id", "map", "--child-frame-id", f"{ns}/odom"], parameters=[sim])]
    for pkg, exe in (("nav2_controller", names[0]), ("nav2_planner", names[1]), ("nav2_behaviors", names[2]),
                     ("nav2_bt_navigator", names[3])):
        out.append(Node(package=pkg, executable=exe, name=exe, namespace=ns, output="screen",
                        parameters=[tmp.name, sim], remappings=act if exe == "bt_navigator" else []))
    out.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_nav",
                    namespace=ns, output="screen", parameters=[{**sim, "autostart": True, "node_names": names}]))
    return out


class _NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True                       # rcl 파라미터 파서는 yaml 별칭 (&, *) 을 못 읽는다


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ns", default_value="robot1", description="로봇 이름 = 네임스페이스"),
        DeclareLaunchArgument("map", default_value="~/ares_maps/hospital_fire_disaster.yaml"),
        DeclareLaunchArgument("params", default_value="", description="Nav2 설정 (비우면 config/nav2_robot1.yaml)"),
        DeclareLaunchArgument("start_map", default_value="true",
                              description="false: map_server 와 map → odom 변환을 다른 launch 가 이미 냄"),
        DeclareLaunchArgument("ros_domain_id", default_value="102"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        OpaqueFunction(function=_setup),
    ])
