"""公共启动入口。两个适配器均不接触底盘。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def stop_launch(event, context):
    # 普通 Shutdown 会吞掉子进程错误，批量实验可能把失败记为成功。
    if context.is_shutdown:
        return None
    if event.returncode != 0:
        raise RuntimeError(f'{event.process_name} 异常退出，状态码 {event.returncode}')
    return [Shutdown()]


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    config = Path(get_package_share_directory('tracking_bringup')) / 'config'
    # controller:=... 直接选择控制器，YAML 只提供算法参数。
    mode = value('controller')
    vehicle = str(config / 'vehicles' / (value('vehicle') + '.yaml'))
    site = value('site')
    kind = value('trajectory')
    if site:
        if mode == 'keyboard':
            raise ValueError('键盘模式无需选择场地，请去掉 site 参数')
        folder = Path(site).expanduser()
        if not folder.is_absolute() and len(folder.parts) == 1:
            folder = Path('maps') / folder
        filename = (folder / 'trajectories' / f'{kind}.yaml').resolve()
        if not filename.is_file():
            raise ValueError(f'找不到轨迹 {filename}，请先用 trajectory_editor 导出')
        trajectory = {'trajectory_file': str(filename)}
    elif kind == 'figure_eight':
        trajectory = str(config / 'trajectories' / 'figure_eight.yaml')
    else:
        raise ValueError('圆形或圆角矩形需要指定 site，例如 site:=demo')
    if mode == 'keyboard':
        if value('mode') != 'simulation':
            raise ValueError('CSV 回放没有执行机构，键盘联调请使用 simulation.launch.py')
        if value('experiment') != '1' or value('speed'):
            raise ValueError('键盘直接控制速度和转角，不使用 speed 或时延实验')
        if value('live') == 'false':
            raise ValueError('纯终端请使用 ros2 run vehicle_sim_bridge keyboard_sim')
        # launch 不转发交互终端按键。窗口入口在进程内创建唯一的 ControlNode。
        return [SetEnvironmentVariable('ROS_DOMAIN_ID', '91'),
                Node(package='vehicle_sim_bridge', executable='keyboard_sim',
                     parameters=[vehicle, {'controller': mode, 'live': True}],
                     output='screen', on_exit=stop_launch)]

    params = [
        vehicle,
        trajectory,
        str(config / 'controllers' / (mode + '.yaml')),
        str(config / 'experiments' / ('experiment_' + value('experiment') + '.yaml')),
        {'controller': mode},
    ]
    if value('speed'):
        params.append({'experiment_speed': float(value('speed'))})
    if value('mode') == 'simulation':
        adapter = Node(package='vehicle_sim_bridge', executable='sim_bridge',
                       parameters=params + [{'live': value('live') == 'true'}],
                       output='screen', on_exit=stop_launch)
    else:
        csv = Path(value('csv')).expanduser()
        if not csv.is_file():
            raise ValueError('离线回放需要 csv:=路径，不能连接车辆')
        adapter = Node(package='vehicle_real_bridge', executable='replay',
                       parameters=[{'csv': str(csv.resolve()), 'site_coordinates': bool(site)}],
                       output='screen', on_exit=stop_launch)
    control = Node(package='tracking_control', executable='control_node',
                   parameters=params, output='screen', on_exit=stop_launch)
    domain = '89' if value('mode') == 'simulation' else '90'
    return [SetEnvironmentVariable('ROS_DOMAIN_ID', domain), control, adapter]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=['simulation', 'offline']),
        DeclareLaunchArgument('vehicle', default_value='fr07', choices=['fr07']),
        DeclareLaunchArgument('site', default_value=''),
        DeclareLaunchArgument('trajectory', default_value='figure_eight',
                              choices=['circle', 'rounded_rectangle', 'figure_eight']),
        DeclareLaunchArgument('controller', default_value='pure_pursuit',
                              choices=['pure_pursuit', 'preview', 'pid', 'keyboard']),
        DeclareLaunchArgument('experiment', default_value='1', choices=['1', '2']),
        DeclareLaunchArgument('speed', default_value='', choices=['', '2', '2.0', '2.2', '4', '4.0', '5', '5.0']),
        DeclareLaunchArgument('live', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('csv', default_value=''),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        OpaqueFunction(function=start),
    ])
