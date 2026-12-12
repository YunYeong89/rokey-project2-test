"""세웅님 mission_real.launch.py 를 그대로 불러오되, path_follower 기본 yaml 위에 follower_params 값만 덮는다.

    ros2 launch ~/ares_int_run/mission_real_override.launch.py config:=.. robots:=2 [follower_params:=<yaml>] ...
    브리지 --cmd-smooth skip-arc 와 path_follower_arc.yaml 은 꼭 짝으로 쓴다.
원리: ares_control 의 설정 폴더만 바꾼 겹침 폴더 (overlay/) 를 만들어 AMENT_PREFIX_PATH 앞에 둔다. 원본은 바꾸지 않는다.
"""
import os
import shutil

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ARC = '~/ares-bridge-test/src/ares_planning/config/path_follower_arc.yaml'
OVERLAY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'overlay')


def _params(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def _setup(context):
    extra = os.path.expanduser(LaunchConfiguration('follower_params').perform(context))
    src = os.environ.get('ARES_CONTROL_PREFIX') or get_package_prefix('ares_control')
    over = _params(extra)
    base = _params(os.path.join(src, 'share/ares_control/config/path_follower.yaml'))
    unknown = set(over) - set(base)
    if unknown:
        raise RuntimeError(f'path_follower 에 없는 파라미터: {unknown}')
    shutil.rmtree(OVERLAY, ignore_errors=True)
    for d in ('share/ares_control/config', 'share/ament_index/resource_index/packages', 'lib'):
        os.makedirs(os.path.join(OVERLAY, d))
    open(os.path.join(OVERLAY, 'share/ament_index/resource_index/packages/ares_control'), 'w').close()
    os.symlink(os.path.join(src, 'lib/ares_control'), os.path.join(OVERLAY, 'lib/ares_control'))
    with open(os.path.join(OVERLAY, 'share/ares_control/config/path_follower.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump({'/**': {'ros__parameters': {**base, **over}}}, f)
    os.environ['AMENT_PREFIX_PATH'] = OVERLAY + os.pathsep + os.environ['AMENT_PREFIX_PATH']
    real = os.path.join(get_package_share_directory('ares_mission'), 'launch', 'mission_real.launch.py')
    return [LogInfo(msg=f'[override] path_follower 덮어쓰기 {over} ← {extra}'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(real))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('follower_params', default_value=ARC, description='path_follower 값을 덮을 yaml'),
        OpaqueFunction(function=_setup)])
