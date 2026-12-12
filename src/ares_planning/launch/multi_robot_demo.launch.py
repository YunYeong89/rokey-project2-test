"""Go2 두 대 (scout · support) 데모: 공용 지도 + 로봇별 A* 경로 계획 · 추종 (+ 가짜 Go2 또는 Isaac 두 대 브리지).

    ros2 launch ares_planning multi_robot_demo.launch.py use_fake_go2:=false      # Isaac (run_multi_bridge.sh)
    ros2 launch ares_planning multi_robot_demo.launch.py                          # fake_go2 두 대 (sim time 끔)
    ros2 launch ares_planning multi_robot_demo.launch.py robots:=scout spawns:="-4.8,4.0,0.0"   # 한 대

ROS_DOMAIN_ID: 이 launch 가 띄우는 노드는 ros_domain_id (기본 102) 를 쓴다. ros2 topic 등 다른 터미널도
export ROS_DOMAIN_ID=102 로 맞출 것 (같은 네트워크의 다른 로봇 PC 가 101 을 쓴다).

시간: use_sim_time (기본 true) 을 모든 노드 (map_server, static TF, planner, follower, rosbridge) 에 준다.
    /clock 은 Isaac 브리지가 시뮬레이션 시간으로 발행한다. fake_go2 는 /clock 이 없으므로
    use_fake_go2:=true 면 use_sim_time 을 자동으로 false 로 바꾼다 (로그에 표시).

좌표 (localization)
    static (기본): map → scout/odom, map → support/odom 둘 다 항등 static TF + map_server (map 인자).
        브리지 odom 위치는 Isaac world 좌표 그대로라 map = Isaac world. 지도 · 조난자 정답과 바로 비교된다.
    slam: 다음 단계 (map → scout/odom 은 slam_toolbox, map → support/odom 은 항등). 아직 없음 → 오류로 알린다.

실행되는 것 (<ns> = robots 인자의 이름, 기본 scout, support)
    /map_server + /lifecycle_manager_map            /map (OccupancyGrid, TRANSIENT_LOCAL, 공용)
    static_transform_publisher x N                   TF map → <ns>/odom (항등)
    /<ns>/path_planner                               goal_pose → plan, plan_status   (plan frame: map)
    /<ns>/path_follower                              plan + odom → cmd_vel (20 Hz), follow_status
    /<ns>/fake_go2 (use_fake_go2:=true)              cmd_vel → odom (50 Hz) + TF <ns>/odom → <ns>/base_link
    rosbridge_websocket                              ws://0.0.0.0:<port> (기본 9090)
    (Isaac 브리지가 내는 것: /clock, /<ns>/odom, /<ns>/scan, TF <ns>/odom → <ns>/base_link → <ns>/lidar_link)

frame 이름
    odom_frame / base_frame 인자는 템플릿 ({ns} → 이름), 기본 '{ns}/odom', '{ns}/base_link'.
    Isaac 두 대 브리지 (run_go2_multi_bridge.py) 의 기본값과 같다. 바꾸면 브리지의 --odom-frame/--base-frame 도 같이.
    path_planner · path_follower 는 TF 를 쓰지 않고 odom 토픽의 pose 를 map 좌표로 그대로 쓴다
    (odom frame 이름 파라미터가 없고 필요하지도 않다. map → <ns>/odom 이 항등이라는 가정에 기댄다.
    slam 단계에서 map → scout/odom 이 항등이 아니게 되면 path_follower 가 TF 로 map 좌표를 얻도록 고쳐야 한다).
    두 로봇은 경로 계획에서 서로를 장애물로 보지 않는다 (지도만 본다). /<ns>/scan 은 아직 아무 노드도 쓰지 않음.

알려진 문제: path_follower 의 진전 판정은 남은 경로가 아니라 목표까지 직선 거리를 본다 (pure_pursuit.py).
    그래서 처음 10 s 넘게 목표에서 멀어지는 우회 경로는 FAILED 가 된다.
    노드는 고치지 않고 이 launch 에 stuck_timeout 인자만 두었다 (기본 10.0 = 원래 값).
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

DEFAULT_MAP = os.path.join("~", "ares_maps", "hospital_fire_disaster.yaml")
DEFAULT_SPAWNS = "-4.8,4.0,0.0;-2.0,4.0,0.0"     # run_go2_multi_bridge.py 기본값과 같다
DEFAULT_ROBOTS = "scout,support"                  # run_go2_multi_bridge.py --names 기본값과 같다


def parse_robots(text):
    names = [s.strip() for s in str(text).split(",") if s.strip()]
    if not names or len(set(names)) != len(names):
        raise RuntimeError(f"robots 는 쉼표로 나눈 서로 다른 이름: {text!r}")
    return names


def parse_spawns(text, n):
    items = [s.strip() for s in str(text).split(";") if s.strip()]
    if len(items) < n:
        raise RuntimeError(f"spawns 에 로봇 {n} 대 분량이 없습니다: {text!r}")
    out = []
    for s in items[:n]:
        vals = [float(v) for v in s.split(",")]
        if len(vals) != 3:
            raise RuntimeError(f"spawn 은 x,y,yaw 세 값: {s!r}")
        out.append(tuple(vals))
    return out


def _setup(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    map_yaml = os.path.abspath(os.path.expanduser(lc("map")))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f"지도 파일이 없습니다: {map_yaml} (map:=/경로/지도.yaml 로 지정)")
    names = parse_robots(lc("robots"))
    n = len(names)
    spawns = parse_spawns(lc("spawns"), n)
    sim = lc("use_sim_time").lower() in ("1", "true")
    use_fake = lc("use_fake_go2").lower() in ("1", "true")
    localization = lc("localization")
    if localization == "slam":
        raise RuntimeError("localization:=slam 은 다음 단계에서 붙인다 (slam_toolbox 가 map → scout/odom, "
                           "map → support/odom 은 항등). 지금은 localization:=static")
    if localization != "static":
        raise RuntimeError(f"localization 은 static 또는 slam: {localization!r}")
    sim_note = ""
    if use_fake and sim:
        sim = False
        sim_note = " (use_fake_go2 라 /clock 이 없어 use_sim_time 을 false 로)"
    odom_tpl, base_tpl = lc("odom_frame"), lc("base_frame")
    domain = lc("ros_domain_id")
    stuck_timeout = float(lc("stuck_timeout"))
    follower_params = os.path.expanduser(lc("follower_params"))      # 비우면 기본 yaml 만
    if follower_params and not os.path.isfile(follower_params):
        raise RuntimeError(f"follower_params 파일이 없습니다: {follower_params}")
    common = {"use_sim_time": sim}

    planning_cfg = PathJoinSubstitution([FindPackageShare("ares_planning"), "config", "path_planner.yaml"])
    control_cfg = PathJoinSubstitution([FindPackageShare("ares_control"), "config", "path_follower.yaml"])

    shell_domain = os.environ.get("ROS_DOMAIN_ID", "")
    actions = [
        LogInfo(msg=f"[multi_robot_demo] ROS_DOMAIN_ID={domain} 지도={map_yaml} 로봇 {names} "
                    + ("fake_go2" if use_fake else "Isaac 브리지 (isaacpjt/scripts/run_multi_bridge.sh)")
                    + f" localization={localization} use_sim_time={str(sim).lower()}{sim_note}"),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[{**common, "yaml_filename": map_yaml, "topic_name": "map", "frame_id": "map"}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_map", output="screen",
             parameters=[{**common, "autostart": True, "node_names": ["map_server"]}]),
    ]
    if shell_domain != domain:
        actions.insert(0, LogInfo(msg=f"[multi_robot_demo] 주의: 이 셸의 ROS_DOMAIN_ID='{shell_domain}' ≠ {domain}. "
                                      f"노드는 {domain} 으로 띄운다. 확인용 터미널도 export ROS_DOMAIN_ID={domain}"))

    for ns, (sx, sy, syaw) in zip(names, spawns):
        odom_frame = odom_tpl.format(ns=ns)
        base_frame = base_tpl.format(ns=ns)
        actions += [
            LogInfo(msg=f"[multi_robot_demo] /{ns}: TF map → {odom_frame} → {base_frame}"
                        + (f", fake_go2 시작 ({sx}, {sy}, {syaw})" if use_fake else "")),
            Node(package="tf2_ros", executable="static_transform_publisher", name=f"map_to_{ns}_odom",
                 arguments=["--frame-id", "map", "--child-frame-id", odom_frame], parameters=[common]),
            Node(package="ares_planning", executable="path_planner", name="path_planner",
                 namespace=ns, output="screen",
                 parameters=[planning_cfg, {**common, "map_yaml": "", "map_topic": "/map"}]),
            Node(package="ares_control", executable="path_follower", name="path_follower",
                 namespace=ns, output="screen",
                 parameters=[control_cfg, *([follower_params] if follower_params else []),
                             {**common, "stuck_timeout": stuck_timeout}]),
        ]
        if use_fake:
            actions.append(Node(package="ares_control", executable="fake_go2", name="fake_go2",
                                namespace=ns, output="screen",
                                parameters=[{**common, "start_x": sx, "start_y": sy, "start_yaw": syaw,
                                             "odom_frame": odom_frame, "base_frame": base_frame}]))
    actions.append(IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("rosbridge_server"), "launch", "rosbridge_websocket_launch.xml"])),
        launch_arguments={"port": lc("port"), "use_sim_time": str(sim).lower()}.items(),
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=DEFAULT_MAP, description="map_server 형식 지도 yaml (~ 사용 가능)"),
        DeclareLaunchArgument("robots", default_value=DEFAULT_ROBOTS,
                              description="로봇 이름 = namespace, 쉼표로 (기본 scout,support)"),
        DeclareLaunchArgument("spawns", default_value=DEFAULT_SPAWNS,
                              description='fake_go2 시작 위치 "x,y,yaw;x,y,yaw" (robots 순서, Isaac 의 --spawns 와 맞출 것)'),
        DeclareLaunchArgument("localization", default_value="static",
                              description="static: map → <ns>/odom 항등 + map_server. slam: 다음 단계 (아직 없음)"),
        DeclareLaunchArgument("odom_frame", default_value="{ns}/odom", description="odom frame 템플릿"),
        DeclareLaunchArgument("base_frame", default_value="{ns}/base_link", description="base frame 템플릿"),
        DeclareLaunchArgument("port", default_value="9090", description="rosbridge websocket 포트"),
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="시뮬레이션 시간 (/clock 은 Isaac 브리지). use_fake_go2:=true 면 자동 false"),
        DeclareLaunchArgument("use_fake_go2", default_value="true",
                              description="false 면 fake_go2 를 띄우지 않는다 (Isaac 두 대 브리지 사용)"),
        DeclareLaunchArgument("stuck_timeout", default_value="10.0",
                              description="path_follower: 목표까지 직선 거리가 이 시간 [s] 동안 줄지 않으면 FAILED."
                                          " 처음에 목표에서 멀어지는 우회 경로는 정상인데도 FAILED 가 나므로 시험 때 늘린다"),
        DeclareLaunchArgument("follower_params", default_value="",
                              description="path_follower 파라미터를 덮어쓸 yaml (예: config/path_follower_nvidia.yaml)"),
        DeclareLaunchArgument("ros_domain_id", default_value="102",
                              description="이 launch 의 노드가 쓰는 ROS_DOMAIN_ID (기본 102)"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        OpaqueFunction(function=_setup),
    ])
