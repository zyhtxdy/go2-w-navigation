"""独立任务入口；原有在线、离线 launch 不引用本文件。"""
import math
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


class WorkAlignmentParams(RewrittenYaml):
    def substitute_params(self, parameters, rewrites):
        super().substitute_params(parameters, rewrites)
        controller = parameters['controller_server']['ros__parameters']
        if 'goal_checker' not in controller['goal_checker_plugins']:
            raise ValueError('网页精对准要求普通导航的到点检查器名为 goal_checker')
        controller['controller_plugins'].append('WorkAlign')
        controller['goal_checker_plugins'].append('work_goal_checker')
        controller['WorkAlign'] = dict(plugin='navigation_bringup::WorkAlignController')
        controller['work_goal_checker'] = dict(
            plugin='nav2_controller::StoppedGoalChecker',
            xy_goal_tolerance=.05, yaw_goal_tolerance=math.pi / 180,
            trans_stopped_velocity=.025, rot_stopped_velocity=.035, stateful=False)


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    def flag(name):
        if value(name).lower() not in ('true', 'false'):
            raise ValueError(name + ' 必须是 true 或 false')
        return value(name).lower() == 'true'
    public = Path(value('public_api_root')).expanduser().resolve()
    if not (public / 'server/adapter/contract.py').is_file():
        raise ValueError('public_api_root 必须指向 dog-task-api 根目录')
    if not os.environ.get('DOG_CTRL_TOKEN', '').strip():
        raise ValueError('请先 export DOG_CTRL_TOKEN；凭证不写入源码或 launch 参数')
    if flag('physical_commands') and flag('use_sim_time'):
        raise ValueError('use_sim_time=true 禁止 physical_commands=true')
    data = Path(value('data_dir')).expanduser().resolve()
    socket = data / 'adapter.sock'
    if len(str(socket).encode()) >= 104:
        raise ValueError('data_dir 太长，Unix socket 路径必须少于 104 字节')
    navigation = Path(get_package_share_directory('go2_offline_navigation'))
    actions = []
    if flag('start_navigation'):
        params = WorkAlignmentParams(source_file=value('params_file'), param_rewrites={})
        actions.append(GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / 'launch/offline_nav.launch.py')),
            launch_arguments=dict(database=value('database'), map_directory=value('map_directory'),
                use_sim_time=value('use_sim_time'), params_file=params,
                default_goal_checker_id='goal_checker',
                start_odometry=value('start_odometry'), lidar_driver=value('lidar_driver'),
                publish_known_map='true', start_navigation='true', start_cmd_vel_bridge='false').items())]))
    bridge = Path(get_package_share_directory('go2_cmd_vel_bridge'))
    guard = Node(package='go2_task_adapter', executable='task_velocity_guard', output='screen',
        parameters=[str(bridge / 'config/go2_cmd_vel.yaml'),
                    dict(use_sim_time=flag('use_sim_time'), physical_commands=flag('physical_commands'),
                         input_topic='/go2/offline/cmd_vel',
                         state_dir=str(data), manual_control=flag('manual_control'),
                         posture_control=flag('posture_control'),
                         forward_compensation_enabled=flag('forward_compensation'),
                         angular_compensation_enabled=flag('angular_compensation'))])
    adapter = Node(package='go2_task_adapter', executable='task_adapter', output='screen',
        additional_env={'DOG_TASK_API_ROOT': str(public)},
        parameters=[dict(use_sim_time=flag('use_sim_time'), work_alignment=flag('start_navigation'),
            battery_topic=ParameterValue(value('battery_topic'), value_type=str))], arguments=[
            '--socket', str(socket), '--data-dir', str(data),
            '--database', value('database'), '--map-directory', value('map_directory'),
            '--map-name', value('map_name'), '--manual-control', value('manual_control'),
            '--posture-control', value('posture_control')])
    # 进程先启动，但服务端必须等 socket 创建成功；不要用固定 sleep 猜就绪。
    server = ExecuteProcess(cmd=[sys.executable, '-c',
        'import os,runpy,socket,sys,time\n'
        'path=sys.argv.pop(1); deadline=time.monotonic()+30\n'
        'while not os.path.exists(path):\n'
        ' if time.monotonic()>deadline: raise SystemExit("等待适配器 socket 超时")\n'
        ' time.sleep(.05)\n'
        'sys.argv[0]="server"\n'
        'runpy.run_module("server",run_name="__main__")', str(socket),
        '--adapter-socket', str(socket), '--data-dir', str(data),
        '--host', '127.0.0.1', '--port', value('api_port')], cwd=str(public), output='screen',
        additional_env={'PYTHONPATH': str(public)})
    actions.extend([guard, adapter, server])
    for process in (guard, adapter, server):
        actions.append(RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='任务接口关键进程退出，关闭本入口'))])))
    if flag('start_web'):
        display_url = ''
        if flag('start_display'):
            from go2_offline_navigation.map_io import load_map, map_identity
            metadata, support, obstacles = load_map(value('map_directory'), value('database'))
            native = map_identity(metadata, support, obstacles)
            actions.append(Node(package='go2_task_adapter', executable='task_display',
                additional_env={'DOG_TASK_API_ROOT': str(public)},
                parameters=[dict(use_sim_time=flag('use_sim_time'),
                    path_topic='/tracking_path' if flag('start_navigation') else '/plan')], arguments=[
                    '--port', value('display_port'), '--expected-map-id', native['map_id']], output='screen'))
            display_url = 'http://127.0.0.1:' + value('display_port')
        actions.append(Node(package='go2_task_adapter', executable='task_web',
            additional_env={'DOG_TASK_API_ROOT': str(public)}, arguments=[
            '--base-url', 'http://127.0.0.1:' + value('api_port') + '/api/v1',
            '--port', value('web_port'), '--manual-control', value('manual_control'),
            '--display-url', display_url], output='screen'))
    return actions


def generate_launch_description():
    navigation = Path(get_package_share_directory('go2_offline_navigation'))
    arguments = dict(
        public_api_root=os.environ.get('DOG_TASK_API_ROOT', ''),
        data_dir='/tmp/go2-task-api', map_name='go2_lab',
        use_sim_time='false', physical_commands='false', start_navigation='false',
        start_odometry='true', lidar_driver='hesai', start_web='true',
        forward_compensation='true', angular_compensation='true',
        manual_control='true', posture_control='true', battery_topic='/lf/lowstate',
        api_port='18090', web_port='18291', start_display='true', display_port='18092',
        params_file=str(navigation / 'config/nav2_mppi_params.yaml'))
    return LaunchDescription([
        DeclareLaunchArgument('database', description='本组已有重定位数据库目录'),
        DeclareLaunchArgument('map_directory', description='与数据库匹配的离线地形地图目录'),
        *[DeclareLaunchArgument(key, default_value=value) for key, value in arguments.items()],
        OpaqueFunction(function=start),
    ])
