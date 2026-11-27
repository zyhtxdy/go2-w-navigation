"""真实公共 HTTP + Unix socket 联调；导航执行使用确定性替身，不接真狗。"""
import http.client
import json
import os
import threading
import time

import pytest
if not os.environ.get('DOG_TASK_API_ROOT'):
    pytest.skip('需要公共 dog-task-api 仓库', allow_module_level=True)
from go2_task_adapter.adapter import NavigationAdapter
from go2_task_adapter.maps import PublishedMap
from go2_task_adapter.public import AdapterShell
from server.http import Application
from server.transport.proxy import AdapterProxy
from support import Backend
from test_maps import map_data


def test_real_http_socket_prepare_task_pause_resume_cancel_and_map_identity(tmp_path, map_data):
    source, database = map_data
    run = tmp_path / 'runtime'
    published = PublishedMap(source, database, run)
    backend = Backend()
    backend.auto_controls = True
    adapter = NavigationAdapter(published, backend)
    # pytest 的临时目录可能很长；UDS 固定用独立短目录。
    import tempfile
    with tempfile.TemporaryDirectory(prefix='go2-task-test-') as socket_dir:
        path = socket_dir + '/adapter.sock'
        shell = AdapterShell(adapter, path, adapter.revoke_local).start()
        stopped = threading.Event()
        failures = []
        def loop():
            try:
                while not stopped.wait(.02):
                    backend.advance()
                    adapter.tick()
            except BaseException as error:
                failures.append(error)
        thread = threading.Thread(target=loop)
        thread.start()
        proxy = app = None
        try:
            proxy = AdapterProxy(path, str(run))
            app = Application(proxy, str(run), 'only-local-test-token', port=0)
            app.start()
            port = app.server.server_address[1]
            def request(path, body=None):
                connection = http.client.HTTPConnection('127.0.0.1', port, timeout=3.)
                connection.request('GET' if body is None else 'POST', '/api/v1/' + path,
                    body=json.dumps(body) if body is not None else None,
                    headers={'Content-Type': 'application/json', 'Authorization': 'Bearer only-local-test-token'})
                response = connection.getresponse()
                content = response.read()
                connection.close()
                return response.status, json.loads(content)
            def wait(predicate, timeout=6.):
                deadline = time.monotonic() + timeout
                state = None
                while time.monotonic() < deadline:
                    request('heartbeat', {})
                    state = request('state')[1]
                    if predicate(state):
                        return state
                    assert not failures, failures
                    time.sleep(.04)
                raise AssertionError(json.dumps(state, ensure_ascii=False, indent=2))
            assert request('maps')[1]['maps'][0]['map_id'] == published.map_id
            request('heartbeat', {})
            status, result = request('prepare', dict(operator='本机软件测试', map_id=published.map_id))
            assert status == 202, result
            wait(lambda state: state['robot']['state'] == 'READY')
            backend.sample['battery_percent'] = 12
            wait(lambda state: state['telemetry']['battery_percent'] == 12 and
                 any(item['code'] == 'BATTERY_LOW' for item in state['robot']['warnings']))
            task = dict(operator='本机软件测试', map_id=published.map_id,
                        stops=[dict(x=1., y=0., yaw_deg=0., type='stop')])
            status, result = request('tasks', task)
            assert status == 202, result
            task_id = result['task']['id']
            wait(lambda state: state['task']['state'] == 'RUNNING' and bool(backend.goals))
            status, result = request(f'tasks/{task_id}/pause', {})
            assert status == 202, result
            wait(lambda state: state['task']['state'] == 'PAUSED')
            assert not backend.lease['enabled']
            status, result = request(f'tasks/{task_id}/continue', dict(operator='本机软件测试'))
            assert status == 202, result
            wait(lambda state: state['task']['state'] == 'RUNNING' and len(backend.goals) == 2)
            status, result = request(f'tasks/{task_id}/cancel', {})
            assert status == 202, result
            wait(lambda state: state['task']['state'] == 'CANCELED')
            assert not backend.lease['enabled']
            status, result = request('tasks', task)
            assert status == 202, result
            wait(lambda state: len(backend.goals) == 3)
            backend.sample['pose']['x'] = 1.
            backend.goals[-1]['state'] = 'succeeded'
            wait(lambda state: state['task']['state'] == 'SUCCEEDED')
            status, result = request('tasks', task)
            assert status == 202, result
            tid = result['task']['id']
            wait(lambda state: state['task']['state'] == 'RUNNING')
            assert request('manual/takeover', {})[0] == 202
            wait(lambda state: state['manual']['state'] == 'active' and state['task']['state'] == 'PAUSED')
            assert not backend.lease['enabled']
            assert request('manual/handback', dict(operator='本机软件测试'))[0] == 202
            wait(lambda state: state['manual']['state'] == 'idle')
            assert request('state')[1]['task']['state'] == 'PAUSED'
            assert request(f'tasks/{tid}/cancel', {})[0] == 202
            wait(lambda state: state['task']['state'] == 'CANCELED')
            count = len(backend.goals)
            status, result = request('tasks', task)
            assert status == 202, result
            tid = result['task']['id']
            wait(lambda state: len(backend.goals) > count)
            detail = '全局规划：当前位置接入可通行地面的连接段被判定为碰撞'
            backend.goals[-1].update(state='failed', reason=detail)
            paused = wait(lambda state: state['task']['state'] == 'PAUSED')
            assert paused['task']['pause_reason']['message'] == detail
            assert request(f'tasks/{tid}/cancel', {})[0] == 202
            wait(lambda state: state['task']['state'] == 'CANCELED')
            wait(lambda state: state['allowed']['posture']['ok'])
            assert request('posture', dict(operator='本机软件测试', target='lie'))[0] == 202
            wait(lambda state: state['robot']['posture'] == 'lying')
            # 模式已经到 lying 还不代表公共服务已取走新的完成证据；等姿态事务结束再发下一动作。
            wait(lambda state: state['allowed']['prepare']['ok'])
            assert request('posture', dict(operator='本机软件测试', target='stand'))[0] == 202
            wait(lambda state: state['robot']['posture'] == 'standing')
            assert request('state')[1]['robot']['state'] != 'READY'
            assert not failures
        finally:
            if app:
                app.close()
            elif proxy:
                proxy.close()
            shell.close()
            adapter.close()
            stopped.set()
            thread.join(timeout=2.)
