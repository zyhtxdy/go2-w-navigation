"""任务适配器入口；实例锁、独立执行线程、公共套接字外壳。"""
import argparse
import fcntl
from pathlib import Path
import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from go2_task_adapter.adapter import NavigationAdapter
from go2_task_adapter.maps import PublishedMap
from go2_task_adapter.public import AdapterShell
from go2_task_adapter.ros_backend import RosBackend


def main():
    parser = argparse.ArgumentParser(description='Go2W 任务接口适配器，不自动站起机器狗')
    parser.add_argument('--socket', required=True)
    parser.add_argument('--data-dir', required=True)
    parser.add_argument('--map-directory', required=True)
    parser.add_argument('--database', required=True)
    parser.add_argument('--map-name', default='go2_lab')
    parser.add_argument('--manual-control', choices=('true', 'false'), default='true')
    parser.add_argument('--posture-control', choices=('true', 'false'), default='true')
    args, ros_args = parser.parse_known_args()
    directory = Path(args.data_dir).expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=True)
    # 先取独占锁，再导出地图，避免第二个进程覆盖正在服务的地图索引。
    lockfile = (directory / 'adapter.lock').open('a')
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=ros_args)
    node = Node('go2_task_adapter')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    adapter = shell = None
    stopped = threading.Event()
    failure = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    try:
        published = PublishedMap(args.map_directory, args.database, directory, args.map_name)
        backend = RosBackend(node, published)
        adapter = NavigationAdapter(published, backend, manual_control=args.manual_control == 'true',
                                    posture_control=args.posture_control == 'true',
                                    work_alignment=node.declare_parameter('work_alignment', False).value)
        shell = AdapterShell(adapter, args.socket, adapter.revoke_local)
        shell.start()
        def worker():
            try:
                while not stopped.wait(.05):
                    adapter.tick()
                    if shell.failure:
                        raise RuntimeError('公共适配外壳失败') from shell.failure
            except BaseException as error:
                failure.append(error)
                adapter.revoke_local('适配器执行循环异常')
                stopped.set()
        thread = threading.Thread(target=worker, name='task-adapter-loop')
        thread.start()
        node.get_logger().info(f'任务适配器就绪，socket={args.socket}，网页地图={published.map_id}')
        while not stopped.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=.05)
        stopped.set()
        thread.join(timeout=2.)
        if failure:
            raise RuntimeError('任务适配器执行循环停止') from failure[0]
    finally:
        stopped.set()
        if shell is not None:
            shell.close()
        if adapter is not None:
            adapter.close()
            # 输出关闭和目标撤销有机会到达；进程冻结仍由独立保护进程兜底。
            for _ in range(5):
                adapter.tick()
                executor.spin_once(timeout_sec=.02)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lockfile.close()
