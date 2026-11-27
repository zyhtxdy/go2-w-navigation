"""复用公共网页和 SDK 按键逻辑，发布到本组隔离接口，不直接发宇树请求。"""
import argparse
import importlib
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time

from go2_task_adapter.web_assets import make_web_server


class GuardedSdkPublisher:
    def __init__(self):
        import rclpy
        from rclpy.duration import Duration
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        self.rclpy, self.String = rclpy, String
        self.owns_context = not rclpy.ok()
        if self.owns_context:
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('go2_task_web_sdk')
        self.publisher = self.node.create_publisher(String, '/go2/task/manual_request',
            QoSProfile(depth=1, lifespan=Duration(seconds=.3)))
        self.lock = threading.Lock()
        self.state, self.received, self.sequence = {}, -float('inf'), 0
        self.node.create_subscription(String, '/go2/task/guard_state', self.on_state, 1)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self.spin, name='task-web-guard', daemon=True)
        self.thread.start()

    def spin(self):
        while not self.stopped.is_set() and self.rclpy.ok():
            self.executor.spin_once(timeout_sec=.05)

    def on_state(self, message):
        try:
            data = json.loads(message.data)
            now = time.monotonic()
            if not isinstance(data, dict) or not 0 <= now-data.get('sent_at', -float('inf')) < .6:
                return
            with self.lock:
                self.state, self.received = data, now
        except (ValueError, TypeError):
            return

    def publish(self, api_id, parameter):
        with self.lock:
            now = time.monotonic()
            state = self.state
            if (now-self.received >= .6 or state.get('control_owner') != 'manual' or
                    state.get('manual_source') != 'sdk' or not state.get('manual_ticket') or
                    (api_id != 1003 and (state.get('manual_fenced', True) or not state.get('control_live', False)))):
                raise RuntimeError('任务独立输出进程没有确认当前 SDK 控制权')
            self.sequence = max(self.sequence + 1, time.monotonic_ns())
            message = dict(instance_id=state['instance_id'], ticket=state['manual_ticket'],
                           sequence=self.sequence, sent_at=now, api_id=api_id, parameter=parameter)
            self.publisher.publish(self.String(data=json.dumps(message, allow_nan=False)))

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=2.)
        self.executor.shutdown()
        self.node.destroy_node()
        if self.owns_context and self.rclpy.ok():
            self.rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description='本组网页操作台：所有 SDK 指令先经过任务输出进程')
    parser.add_argument('--base-url', default='http://127.0.0.1:18090/api/v1')
    parser.add_argument('--port', type=int, default=18291)
    parser.add_argument('--manual-control', choices=('true', 'false'), default='true')
    parser.add_argument('--display-url', default='')
    args, _ = parser.parse_known_args()  # launch_ros 会附加 --ros-args；本发布器只使用继承的 DDS 环境。
    root = Path(os.environ.get('DOG_TASK_API_ROOT', '')).expanduser().resolve()
    if not (root / 'client/console_server.py').is_file():
        raise SystemExit('请设置 DOG_TASK_API_ROOT')
    if not os.environ.get('DOG_CTRL_TOKEN', '').strip():
        raise SystemExit('请设置 DOG_CTRL_TOKEN')
    sys.path.insert(0, str(root / 'client'))
    console = importlib.import_module('console_server')
    sdk = importlib.import_module('sdk_drive')
    if (Path(console.__file__).resolve() != root / 'client/console_server.py' or
            Path(sdk.__file__).resolve() != root / 'client/sdk_drive.py'):
        raise RuntimeError('载入了另一份网页客户端')
    publisher = server = None
    interrupted = False
    def interrupt(*_):
        nonlocal interrupted
        if not interrupted:
            interrupted = True
            raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        drive = None
        if args.manual_control == 'true':
            publisher = GuardedSdkPublisher()
            drive = sdk.SdkDrive(publisher.publish)
        server = make_web_server(console, args.base_url, os.environ['DOG_CTRL_TOKEN'], port=args.port,
                                 drive=drive, display_url=args.display_url)
        print(f'操作页：http://127.0.0.1:{server.server_port}（网页遥控经独立任务输出进程）', flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.server_close()
        if publisher is not None:
            publisher.close()
