"""使用安装后的真实 launch 启动只读状态页面；无传感器、不起导航、不接真机。"""
import http.client
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

import pytest


def available_port():
    with socket.socket() as candidate:
        candidate.bind(('127.0.0.1', 0))
        return candidate.getsockname()[1]


def test_installed_launch_serves_actual_lab_map_without_navigation_or_motion():
    if not os.environ.get('DOG_TASK_API_ROOT'):
        pytest.skip('需要公共 dog-task-api 仓库')
    root = Path(__file__).resolve().parents[3]
    database = root / 'maps/lab_v1_database'
    map_dir = root / 'maps/lab_v1_navigation_guarded_20261026'
    if not map_dir.is_dir():
        pytest.skip('需要本机已有地图')
    env = dict(os.environ, ROS_DOMAIN_ID='184', ROS_LOCALHOST_ONLY='1',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp', DOG_CTRL_TOKEN='isolated-launch-test')
    for name in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_AUTOMATIC_DISCOVERY_RANGE'):
        env.pop(name, None)
    api, web, display = available_port(), available_port(), available_port()
    with tempfile.TemporaryDirectory(prefix='go2-task-launch-') as run:
        logfile = Path(run) / 'launch.log'
        with logfile.open('w') as output:
            process = subprocess.Popen(['ros2', 'launch', 'go2_task_adapter', 'task_api.launch.py',
                'database:=' + str(database), 'map_directory:=' + str(map_dir),
                'data_dir:=' + run, 'api_port:=' + str(api), 'web_port:=' + str(web),
                'display_port:=' + str(display),
                'start_navigation:=false', 'physical_commands:=false'],
                env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic() + 15.
                while time.monotonic() < deadline:
                    if process.poll() is not None:
                        raise AssertionError(logfile.read_text())
                    try:
                        c = http.client.HTTPConnection('127.0.0.1', api, timeout=.3)
                        c.request('GET', '/api/v1/maps')
                        response = c.getresponse()
                        data = json.loads(response.read())
                        c.close()
                        if response.status == 200 and data['maps']:
                            break
                    except (OSError, ValueError, http.client.HTTPException):
                        pass
                    time.sleep(.05)
                else:
                    raise AssertionError(logfile.read_text())
                c = http.client.HTTPConnection('127.0.0.1', web, timeout=2.)
                c.request('GET', '/')
                response = c.getresponse()
                assert response.status == 200
                assert '机器狗任务控制台' in response.read().decode()
                c.close()
                for endpoint, fragment in (('/app.js', 'showGlobalPlan'), ('/style.css', 'go2-real-plan')):
                    c = http.client.HTTPConnection('127.0.0.1', web, timeout=2.)
                    c.request('GET', endpoint)
                    response = c.getresponse()
                    assert response.status == 200
                    assert fragment in response.read().decode()
                    c.close()
                c = http.client.HTTPConnection('127.0.0.1', web, timeout=2.)
                c.request('GET', '/display/plan.json')
                response = c.getresponse()
                assert response.status == 200
                assert json.loads(response.read())['available'] is False
                c.close()
                c = http.client.HTTPConnection('127.0.0.1', web, timeout=2.)
                c.request('GET', '/console/sdk/status')
                sdk_status = json.loads(c.getresponse().read())
                c.close()
                assert sdk_status['enabled'] is True
                assert sdk_status['can_drive'] is False  # 未申请接管，页面不能开狗。
                c = http.client.HTTPConnection('127.0.0.1', web, timeout=2.)
                c.request('GET', '/display/status')
                response = c.getresponse()
                assert response.status == 200
                display_status = json.loads(response.read())
                assert display_status['points']['fresh'] is False
                assert display_status['obstacles']['fresh'] is False
                c.close()
                # 地图接口先就绪，服务端首次收到适配器观测可能还要一拍。
                deadline = time.monotonic() + 3.
                while True:
                    c = http.client.HTTPConnection('127.0.0.1', api, timeout=2.)
                    c.request('GET', '/api/v1/state')
                    state = json.loads(c.getresponse().read())
                    c.close()
                    if 'physical_commands' in state['diagnostics']['nav']:
                        break
                    assert time.monotonic() < deadline, logfile.read_text()
                    time.sleep(.05)
                assert state['robot']['state'] != 'READY'
                assert state['diagnostics']['nav']['physical_commands'] is False
                assert state['telemetry']['battery_percent'] is None
                # 公共仓的只读一致性档，实际连安装后的服务端，不能用自测替代接口验收。
                check = subprocess.run([sys.executable, '-m', 'tests.conformance',
                    '--base-url', f'http://127.0.0.1:{api}/api/v1', '--profile', 'read',
                    '--report-json', str(Path(run) / 'read.json')],
                    cwd=env['DOG_TASK_API_ROOT'], env=env, capture_output=True, text=True, timeout=20.)
                report = json.loads((Path(run) / 'read.json').read_text())
                assert check.returncode in (0, 2), check.stdout + check.stderr
                assert all(case['category'] != '失败' for case in report['cases']), check.stdout + check.stderr
                not_run = [case for case in report['cases'] if case['category'] != '通过']
                # 无导航不伪报 READY，也不在 read 档主动申请接管；这三项保留缺夹具状态。
                assert len(not_run) == 3
                assert {case['case'].rsplit('.', 1)[-1] for case in not_run} == {
                    'test_operator_00', 'test_operator_01', 'test_operator_03'}
            finally:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3.)
        text = logfile.read_text()
        assert 'Traceback' not in text, text
        assert not (Path(run) / 'adapter.sock').exists(), text
