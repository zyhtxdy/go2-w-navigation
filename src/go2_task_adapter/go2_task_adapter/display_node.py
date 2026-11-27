"""导航数据→原版网页展示HTTP；仅订阅ROS，不发布目标、TF或控制指令。"""
import argparse
from collections import deque
import importlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path as NavPath
from action_msgs.msg import GoalStatusArray
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from go2_task_adapter.display import cloud_points, grid_record, transformed
from go2_task_adapter.plan import PlanView, path_points


def public_display():
    root = Path(os.environ.get('DOG_TASK_API_ROOT', '')).expanduser().resolve()
    if not (root / 'client/display_bridge.py').is_file():
        raise RuntimeError('DOG_TASK_API_ROOT 缺少 client/display_bridge.py')
    sys.path.insert(0, str(root / 'client'))
    module = importlib.import_module('display_bridge')
    if Path(module.__file__).resolve() != root / 'client/display_bridge.py':
        raise RuntimeError('载入了另一份展示协议模块')
    return module


class DisplayNode(Node):
    def __init__(self, latest, expected_map_id, **kwargs):
        super().__init__('go2_task_display', **kwargs)
        self.latest, self.expected_map_id = latest, expected_map_id
        self.declare_parameter('points_topic', '/cloud_registered_body')
        self.declare_parameter('local_costmap_topic', '/local_costmap/costmap_raw')
        self.declare_parameter('path_topic', '/plan')
        self.path_topic = self.get_parameter('path_topic').value
        self.tracking_path = self.path_topic == '/tracking_path'
        self.plan = PlanView(source_topic=self.path_topic)
        self.path_pending, self.path_stamp = None, -1
        self.tracking_clear_stamp = -1
        self.nav_seen, self.nav_goal, self.nav_goal_stamp, self.nav_active = False, None, -1, False
        self.nav_terminal = False
        self.nav_publisher = None
        self.odom_at, self.odom_stamp = -math.inf, -1
        self.ready, self.ready_at, self.map_id = False, -math.inf, None
        self.pending, self.published, self.accepted = {}, {}, {}
        self.last_ros = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.reasons = dict(points='等待实时点云', local='等待局部代价地图', grid='等待局部代价地图')
        self.identity_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/offline_map/identity', self.on_identity, self.identity_qos)
        self.create_subscription(Bool, '/offline_localization/localization_available', self.on_ready, self.identity_qos)
        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, self.get_parameter('points_topic').value,
                                 lambda m: self.receive('points', m), be)
        # best effort订阅可匹配可靠或best effort发布；完整raw图不依赖增量拼接。
        self.create_subscription(Costmap, self.get_parameter('local_costmap_topic').value,
                                 lambda m: self.receive('local', m), be)
        self.create_subscription(NavPath, self.path_topic, self.on_path,
                                 self.identity_qos if self.tracking_path else 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, be)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_navigation, self.identity_qos)
        self.latest.topics = dict(points=self.get_parameter('points_topic').value,
                                 obstacles=self.get_parameter('local_costmap_topic').value + ' [lethal only]',
                                 local_costmap=self.get_parameter('local_costmap_topic').value,
                                 costmap=None, plan=self.path_topic,
                                 status='/offline_localization/localization_available')
        # 展示过期检查用墙钟：暂停bag、停/clock后也必须隐藏旧数据。
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.5, self.tick, clock=self.wall_clock)

    def clear(self, kinds=('points', 'grid', 'local')):
        with self.latest.lock:
            for kind in kinds:
                if getattr(self.latest, kind) is not None:
                    setattr(self.latest, kind, None)
                    self.latest.seq[kind] += 1
                if kind == 'grid':
                    self.latest._grid_cache = None
                if kind in self.latest._cost_cache:
                    self.latest._cost_cache[kind] = None

    def on_identity(self, message):
        try:
            self.map_id = json.loads(message.data).get('map_id')
        except (ValueError, AttributeError):
            self.map_id = None
        if self.map_id != self.expected_map_id:
            self.pending.clear()
            self.clear()
            self.path_pending = None
            self.plan.clear('地图身份不匹配，隐藏旧路径')

    def on_ready(self, message):
        self.ready, self.ready_at = message.data, time.monotonic()
        if not self.ready:
            self.pending.clear()
            self.clear()
            self.path_pending = None
            self.plan.clear('定位未就绪，等待新规划路径')

    def on_odom(self, message):
        stamp = message.header.stamp.sec*1000000000 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds*1e-9 - stamp*1e-9
        if stamp > self.odom_stamp and -.05 <= age < 1.:
            self.odom_stamp, self.odom_at = stamp, time.monotonic()

    def on_navigation(self, message):
        self.nav_seen = True
        if not message.status_list:
            self.nav_active, self.path_pending = False, None
            self.plan.clear('当前没有导航目标')
            return
        # 状态数组会包含历史目标；选最新目标，不能被旧目标的终态清掉新路径。
        _, status = max(enumerate(message.status_list), key=lambda item: (
            item[1].goal_info.stamp.sec*1000000000+item[1].goal_info.stamp.nanosec, item[0]))
        stamp = status.goal_info.stamp.sec*1000000000+status.goal_info.stamp.nanosec
        goal_id = bytes(status.goal_info.goal_id.uuid).hex()
        if stamp < self.nav_goal_stamp:
            return
        if goal_id != self.nav_goal:
            self.nav_goal, self.nav_goal_stamp = goal_id, stamp
            self.nav_terminal = False
            self.nav_publisher = None
            self.plan.clear('新目标已接收，等待新规划路径')
            if self.path_pending is not None:
                path, received, _ = self.path_pending
                path_stamp = path.header.stamp.sec*1000000000+path.header.stamp.nanosec
                self.path_pending = (path, received, goal_id) if path_stamp >= stamp else None
        if self.nav_terminal:
            return  # 已取消/结束的目标不能被迟到的旧执行状态复活。
        self.nav_active = status.status in (1, 2)  # ACCEPTED / EXECUTING
        if not self.nav_active:
            self.nav_terminal = True
            self.path_pending = None
            reason = {3: '目标正在取消', 4: '目标已完成', 5: '目标已取消', 6: '导航失败'}.get(status.status, '目标未执行')
            self.plan.clear(reason + '，已清除规划路径')

    def on_path(self, message):
        stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        pending_stamp = (Time.from_msg(self.path_pending[0].header.stamp).nanoseconds
                         if self.path_pending is not None else -1)
        if not message.poses:
            if self.tracking_path and (stamp < self.path_stamp or
                                       stamp < pending_stamp):
                return
            self.path_pending = None
            if self.tracking_path:
                self.tracking_clear_stamp = max(self.tracking_clear_stamp, stamp)
            else:
                self.path_stamp = max(self.path_stamp, self.get_clock().now().nanoseconds, stamp)
            self.plan.clear('路径跟踪已停止' if self.tracking_path else '规划器已清空路径')
            return
        if stamp <= max(self.path_stamp, pending_stamp) or stamp < self.tracking_clear_stamp:
            return
        self.path_pending = (message, time.monotonic(), self.nav_goal)

    def update_plan(self, gate, wall, ros):
        self.plan.touch()
        if gate or wall-self.odom_at >= 1.:
            self.path_pending = None
            self.plan.clear(gate or '里程计断流，隐藏旧路径')
            return
        if self.nav_seen:
            if not self.nav_active:
                self.path_pending = None
                return
            publishers = self.get_publishers_info_by_topic('/navigate_to_pose/_action/status')
            gids = [bytes(p.endpoint_gid).hex() for p in publishers]
            if len(gids) != 1 or (self.nav_publisher is not None and gids[0] != self.nav_publisher):
                self.path_pending, self.nav_active = None, False
                self.nav_terminal = True
                self.plan.clear('导航动作服务退出或重启，等待新目标路径')
                return
            self.nav_publisher = gids[0]
        if self.path_pending is None:
            # 只计算路径的调试请求没有导航目标，其显示保留30秒。
            view = self.plan.view()
            if not self.nav_seen and view['available'] and view['age_s'] > 30.:
                self.plan.clear('调试规划路径已过期')
            return
        message, received, goal_id = self.path_pending
        stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        try:
            active_tracking = self.tracking_path and self.nav_active
            if (stamp <= 0 or ros-stamp*1e-9 < 0. or wall-received > 2. or
                    (not active_tracking and ros-stamp*1e-9 > 5.)):
                raise ValueError('路径时间戳无效或接收过期')
            if self.nav_seen and (goal_id != self.nav_goal or stamp < self.nav_goal_stamp):
                raise ValueError('旧目标的规划路径，已丢弃')
            points = path_points(message)
            t, q = self.lookup(message)
            self.plan.put(transformed(points, t, q), stamp*1e-9, self.nav_goal)
            self.path_stamp, self.path_pending = stamp, None
        except Exception as exc:
            self.plan.clear('路径暂不可显示：' + str(exc))

    def receive(self, kind, message):
        queue = self.pending.setdefault(kind, deque(maxlen=5))
        # 有界队列只用于等待扫描戳TF追上，不积压整段点云历史。
        queue.append((message, time.monotonic()))

    def lookup(self, message):
        if message.header.frame_id == 'map':
            return (0., 0., 0.), (0., 0., 0., 1.)
        if not message.header.frame_id:
            raise ValueError('输入坐标系为空')
        # 绝不回退最新TF；对应戳暂不可用时由有界队列保留候选，下次重试。
        tr = self.tf.lookup_transform('map', message.header.frame_id,
                                      Time.from_msg(message.header.stamp)).transform
        t, q = tr.translation, tr.rotation
        return (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)

    def flush(self, kind, wall, ros):
        error = None
        for message, received in reversed(self.pending.get(kind, ())):
            stamp = message.header.stamp.sec*1000000000 + message.header.stamp.nanosec
            if stamp <= self.published.get(kind, -1):
                continue  # 重复/乱序消息不能延长展示有效期。
            try:
                if stamp <= 0 or not 0 <= ros-stamp*1e-9 <= 2. or wall-received > 2.:
                    raise ValueError('输入数据过期或时间戳无效')
                t, q = self.lookup(message)
                if kind == 'points':
                    points = transformed(cloud_points(message, self.latest.max_points), t, q)
                    self.latest.put('points', dict(xyz=points.astype('<f4').tobytes(),
                                                  count=len(points), frame='map'))
                else:
                    local = grid_record(message, t, q)
                    obstacles = grid_record(message, t, q, obstacles=True)
                    self.latest.put('local', local)
                    self.latest.put('grid', obstacles)
                self.published[kind] = stamp
                self.accepted[kind] = (received, stamp*1e-9)
                self.reasons[kind] = ''
                if kind == 'local':
                    self.reasons['grid'] = ''
                # 只保留比本次发布更新的候选，防止旧图重复刷新。
                self.pending[kind] = deque((item for item in self.pending[kind]
                    if item[0].header.stamp.sec*1000000000+item[0].header.stamp.nanosec > stamp), maxlen=5)
                return
            except Exception as exc:
                error = str(exc)
        if error:
            self.reasons[kind] = error
            self.clear((kind,) if kind == 'points' else ('local', 'grid'))
            if kind == 'local':
                self.reasons['grid'] = error

    def tick(self):
        wall, ros = time.monotonic(), self.get_clock().now().nanoseconds * 1e-9
        if self.last_ros is not None and ros < self.last_ros:
            self.pending.clear()
            self.published.clear()
            self.clear()
            self.path_pending, self.path_stamp = None, -1
            self.tracking_clear_stamp = -1
            self.nav_seen, self.nav_goal, self.nav_goal_stamp, self.nav_active = False, None, -1, False
            self.nav_terminal = False
            self.odom_at, self.odom_stamp = -math.inf, -1
            self.plan.clear('回放时间倒退，等待新路径')
        self.last_ros = ros
        gate = ('地图身份不匹配' if self.map_id != self.expected_map_id else
                '定位未就绪或定位状态过期' if not self.ready or wall-self.ready_at >= 1. else '')
        self.update_plan(gate, wall, ros)
        if gate:
            self.clear()
            self.reasons = dict(points=gate, grid=gate, local=gate)
        else:
            for kind in ('points', 'local'):
                self.flush(kind, wall, ros)
            # 缓存仍需核源数据年龄；HTTP请求、重复输入、冻结的回放钟都不能续期。
            for kind, (received, stamp) in self.accepted.items():
                if wall-received > 2. or not 0 <= ros-stamp <= 2.:
                    self.clear((kind,) if kind == 'points' else ('local', 'grid'))
                    self.reasons[kind] = '输入断流或数据过期'
                    if kind == 'local':
                        self.reasons['grid'] = self.reasons[kind]
        self.latest.put('status', dict(
            points_reason=self.reasons['points'], obstacles_reason=self.reasons['grid'],
            local_costmap_reason=self.reasons['local'],
            costmap_reason='3D A*不使用二维全局代价地图；请查看底图、实时障碍和局部图',
            localized=not bool(gate), map_id=self.map_id, readonly=True,
            obstacle_source='local_costmap lethal cells; not the global A* obstacle store'))


def make_display_http(latest, plan, host, port, protocol=None):
    protocol = protocol or public_display()
    server = protocol.make_http(latest, host, port)
    base_handler = server.RequestHandlerClass

    class Handler(base_handler):
        def do_GET(self):
            try:
                if self.path == '/display/plan.json':
                    self.send(200, json.dumps(plan.view(), ensure_ascii=False, allow_nan=False).encode())
                else:
                    super().do_GET()
            except (BrokenPipeError, ConnectionResetError):
                pass
    server.RequestHandlerClass = Handler
    return server


def main():
    parser = argparse.ArgumentParser(description='本组只读实时展示服务')
    parser.add_argument('--port', type=int, default=18092)
    parser.add_argument('--expected-map-id', required=True)
    args, ros_args = parser.parse_known_args()
    protocol = public_display()
    latest = protocol.Latest(points_max_age_s=2., grid_max_age_s=2., max_points=8000,
                             local_max_age_s=2.)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = server = thread = None
    stopped = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stopped.set())
    signal.signal(signal.SIGTERM, lambda *_: stopped.set())
    try:
        node = DisplayNode(latest, args.expected_map_id)
        server = make_display_http(latest, node.plan, '127.0.0.1', args.port, protocol)
        thread = threading.Thread(target=server.serve_forever, name='task-display-http', daemon=True)
        thread.start()
        node.get_logger().info(f'只读网页实时展示：http://127.0.0.1:{server.server_port}/display/status')
        while not stopped.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        if thread is not None:
            server.shutdown()
            thread.join(timeout=2.)
        if server is not None:
            server.server_close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
