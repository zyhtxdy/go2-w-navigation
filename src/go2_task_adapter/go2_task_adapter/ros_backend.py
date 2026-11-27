"""本组现有 ROS 接口：观察定位与地图，异步发送和撤销本适配器自己的目标。"""
import hashlib
import json
import math
import threading
import time
import uuid

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Odometry
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from unique_identifier_msgs.msg import UUID
from unitree_go.msg import LowState

from go2_task_adapter.navigation_diagnostics import NavigationDiagnostics


BATTERY_MAX_AGE_S = 3.


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_degrees(q):
    values = (q.x, q.y, q.z, q.w)
    norm = math.sqrt(sum(v * v for v in values))
    if not all(math.isfinite(v) for v in values) or abs(norm - 1.) > .01:
        raise ValueError('无效姿态四元数')
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                   1 - 2 * (q.y * q.y + q.z * q.z)))


class RosBackend:
    def __init__(self, node, published_map):
        self.node, self.map = node, published_map
        self.lock = threading.RLock()
        self.seq = 0
        self.odom_at = self.ready_at = self.guard_at = -math.inf
        self.odom_stamp = 0.
        self.still_since = None
        self.ready = False
        self.guard = {}
        self.native = {}
        self.goals = {}
        self.controls = {}
        self.navigation_diagnostics = None
        self.diagnostic_action = None
        self.battery_percent, self.battery_at = None, -math.inf
        self.control_sequence = 0
        self.body_sequence = None
        self.epoch = 0
        self.graph_at = -math.inf
        self.navigation_epoch = None
        self.lifecycle = {}
        self.lifecycle_pending = {}
        self.lifecycle_clients = {name: node.create_client(GetState, '/' + name + '/get_state')
                                  for name in ('bt_navigator', 'planner_server', 'controller_server')}
        self.reason = '等待定位'
        self.tf = Buffer(cache_time=Duration(seconds=5.))
        self.listener = TransformListener(self.tf, node)
        self.action = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.align_action = ActionClient(node, FollowPath, '/follow_path')
        self.lease_pub = node.create_publisher(String, '/go2/task/lease',
            QoSProfile(depth=1, lifespan=Duration(seconds=.4)))
        self.control_pub = node.create_publisher(String, '/go2/task/control',
            QoSProfile(depth=1, lifespan=Duration(seconds=.4)))
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/offline_map/identity', self.on_map, durable)
        node.create_subscription(Bool, '/offline_localization/ready', self.on_ready, durable)
        node.create_subscription(String, '/offline_localization/status', self.on_reason, durable)
        node.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        node.create_subscription(String, '/go2/task/guard_state', self.on_guard, 1)
        node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_navigation_status, durable)
        node.create_subscription(GoalStatusArray, '/follow_path/_action/status',
                                 lambda msg: self.on_navigation_status(msg, 'align'), durable)
        node.create_subscription(Log, '/rosout', self.on_navigation_log,
            QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        battery_topic = node.declare_parameter('battery_topic', '/lf/lowstate').value
        if battery_topic and not node.get_parameter('use_sim_time').value:
            node.create_subscription(LowState, battery_topic, self.on_battery,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_battery(self, message):
        soc = message.bms_state.soc
        with self.lock:
            self.battery_percent = soc if 0 <= soc <= 100 else None
            self.battery_at = time.monotonic()

    def on_navigation_status(self, message, action='navigate'):
        if not message.status_list:
            return
        _, latest = max(enumerate(message.status_list), key=lambda item: (
            stamp_ns(item[1].goal_info.stamp), item[0]))
        with self.lock:
            if self.navigation_diagnostics is not None and self.diagnostic_action == action:
                self.navigation_diagnostics.update_owner(
                    bytes(latest.goal_info.goal_id.uuid), stamp_ns(latest.goal_info.stamp))

    def on_navigation_log(self, message):
        with self.lock:
            if self.navigation_diagnostics is not None:
                self.navigation_diagnostics.observe(
                    message.name, message.level, message.msg, stamp_ns(message.stamp))

    def on_map(self, message):
        try:
            data = json.loads(message.data)
            with self.lock:
                self.native = data if isinstance(data, dict) else {}
        except ValueError:
            with self.lock:
                self.native = {}

    def on_ready(self, message):
        with self.lock:
            self.ready, self.ready_at = message.data, time.monotonic()

    def on_reason(self, message):
        with self.lock:
            self.reason = message.data

    def on_guard(self, message):
        try:
            data = json.loads(message.data)
            now = time.monotonic()
            if not isinstance(data, dict) or not 0 <= now - data.get('sent_at', -math.inf) < .6:
                return
            with self.lock:
                body_key = (data.get('instance_id'), data.get('sport_sequence'))
                if data.get('sport_age', 1e9) < .6 and body_key != self.body_sequence:
                    self.seq += 1
                    self.body_sequence = body_key
                self.guard, self.guard_at = data, now
                result = data.get('control_result')
                if isinstance(result, dict) and result.get('request_id') in self.controls:
                    control = self.controls[result['request_id']]
                    control['state'] = ('canceled' if control.get('cancel') else result['status'])
                    control['reason'] = result.get('reason', '')
        except (ValueError, TypeError):
            return

    def on_odom(self, message):
        now = time.monotonic()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        current = self.node.get_clock().now().nanoseconds * 1e-9
        v = message.twist.twist
        values = (v.linear.x, v.linear.y, v.angular.z)
        with self.lock:
            if not all(math.isfinite(value) for value in values) or not 0 <= current - stamp < .6:
                self.odom_at, self.still_since = -math.inf, None
                return
            # 重复或倒退的传感器时戳不生成新的停稳证据。
            if stamp <= self.odom_stamp:
                if stamp < self.odom_stamp:
                    self.still_since = None
                return
            gap = now - self.odom_at
            self.seq += 1
            self.odom_at, self.odom_stamp = now, stamp
            still = math.hypot(*values[:2]) < .025 and abs(values[2]) < .035
            self.still_since = ((now if self.still_since is None or gap >= .6 else self.still_since)
                                if still else None)

    def _graph(self, now):
        if now - self.graph_at < .25:
            return
        self.graph_at = now
        infos = self.node.get_publishers_info_by_topic('/navigate_to_pose/_action/status')
        gids = sorted(bytes(info.endpoint_gid).hex() for info in infos)
        self.navigation_epoch = hashlib.sha256(json.dumps(gids).encode()).hexdigest() if len(gids) == 1 else None

    def _lifecycle(self, now):
        for name, client in self.lifecycle_clients.items():
            future = self.lifecycle_pending.get(name)
            if future is not None and future.done():
                try:
                    self.lifecycle[name] = (future.result().current_state.id, now)
                except Exception:
                    self.lifecycle[name] = (0, now)
                self.lifecycle_pending.pop(name)
            state, received = self.lifecycle.get(name, (0, -math.inf))
            if name not in self.lifecycle_pending and now - received >= .5 and client.service_is_ready():
                self.lifecycle_pending[name] = client.call_async(GetState.Request())
        return all(self.lifecycle.get(name, (0, -math.inf))[0] == 3 and
                   now - self.lifecycle.get(name, (0, -math.inf))[1] < 1.5
                   for name in self.lifecycle_clients)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            self._graph(now)
            pose, pose_age = None, 1e9
            try:
                transform = self.tf.lookup_transform('map', 'base_link', Time())
                stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
                age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
                if 0 <= age < .6:
                    p, q = transform.transform.translation, transform.transform.rotation
                    if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                        raise ValueError('无效位置')
                    pose, pose_age = dict(x=p.x, y=p.y, yaw_deg=yaw_degrees(q)), age
            except Exception:
                pass
            odom_age = min(1e9, max(0., now - self.odom_at))
            localized = self.ready and now - self.ready_at < .6 and pose is not None
            guard_fresh = now - self.guard_at < .6
            matched = (self.native.get('map_id') == self.map.native['map_id'] and
                       self.native.get('database_signature') == self.map.native['database_signature'] and
                       bool(self.native.get('session_id')))
            lifecycle_active = self._lifecycle(now)
            alive = self.navigation_epoch is not None and self.action.server_is_ready() and lifecycle_active
            body_age = min(1e9, self.guard.get('sport_age', 1e9) + max(0., now-self.guard_at))
            body_fresh = guard_fresh and body_age < .6
            controls_enabled = self.guard.get('manual_control', False) or self.guard.get('posture_control', False)
            posture = self.guard.get('posture', 'unknown') if body_fresh else 'unknown'
            healthy = localized and matched and alive and odom_age < .6 and guard_fresh
            if controls_enabled and (not body_fresh or posture != 'standing'):
                healthy = False
            if guard_fresh and self.guard.get('estopped'):
                healthy = False
            reason = ('就绪' if healthy else
                      '地图身份不匹配' if not matched else '等待导航动作服务' if not alive else
                      '等待独立速度保护进程' if not guard_fresh else
                      '等待新鲜本体运动状态' if controls_enabled and not body_fresh else
                      '请先站起并等待姿态反馈' if controls_enabled and posture != 'standing' else
                      '软件停车已触发' if self.guard.get('estopped') else
                      '等待新鲜里程计' if odom_age >= .6 else
                      '定位未就绪：' + self.reason if not self.ready else
                      '定位就绪状态更新超时' if now - self.ready_at >= .6 else
                      '取不到新鲜的 map → base_link 位姿')
            return dict(sample_seq=self.seq, pose=pose, pose_age=pose_age,
                odom_age=odom_age, localized=localized, healthy=healthy, reason=reason,
                navigation_alive=alive, navigation_epoch=self.navigation_epoch,
                map_matches=matched, map_epoch=self.native.get('session_id'),
                chassis_still=(self.guard.get('chassis_still') if body_fresh else
                              ((self.still_since is not None and now - self.still_since >= .4)
                               if odom_age < .6 and not controls_enabled else None)),
                sample_age=body_age if body_fresh else odom_age,
                still_age=body_age if controls_enabled else odom_age,
                body_fresh=body_fresh, posture=posture, mode=self.guard.get('mode'),
                battery_percent=(self.battery_percent if 0 <= now-self.battery_at <
                                 BATTERY_MAX_AGE_S else None),
                posture_settled=body_fresh and self.guard.get('posture_settled') is True,
                posture_sequence=self.guard.get('sport_sequence', -1), posture_age=body_age,
                control_owner=self.guard.get('control_owner', 'unknown') if guard_fresh else 'unknown',
                manual_source=self.guard.get('manual_source') if guard_fresh else None,
                guard_fresh=guard_fresh, physical_commands=self.guard.get('physical_commands', False),
                guard_instance=self.guard.get('instance_id'),
                execution_revoked=guard_fresh and self.guard.get('execution_revoked') is True,
                output_silenced=guard_fresh and self.guard.get('output_silenced') is True)

    def armed_for(self, adapter_epoch, operation_id):
        with self.lock:
            return (time.monotonic() - self.guard_at < .6 and
                    self.guard.get('adapter_epoch') == adapter_epoch and
                    self.guard.get('operation_id') == operation_id and self.guard.get('armed') is True)

    def send_lease(self, lease):
        with self.lock:
            if not self.guard.get('instance_id'):
                return
            data = dict(lease, instance_id=self.guard['instance_id'])
            self.lease_pub.publish(String(data=json.dumps(data, allow_nan=False)))
            if lease.get('server_alive', True):
                for request_id, control in self.controls.items():
                    if control['state'] not in ('queued', 'running') or time.monotonic() - control['last_sent'] < .1:
                        continue
                    self.control_sequence += 1
                    payload = dict(instance_id=self.guard['instance_id'], adapter_epoch=lease['adapter_epoch'],
                        sequence=self.control_sequence, sent_at=time.monotonic(), request_id=request_id,
                        action='cancel' if control.get('cancel') else control['action'], target=control['target'])
                    self.control_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
                    control['last_sent'] = time.monotonic()

    def control_begin(self, action, operation_id, target=None):
        with self.lock:
            self.controls[operation_id] = dict(action=action, target=target, state='queued', reason='',
                                                last_sent=-math.inf, cancel=False)
            return operation_id

    def control_result(self, token):
        with self.lock:
            control = self.controls[token]
            return control['state'], control['reason']

    def cancel_control(self, exclude_actions=()):
        with self.lock:
            for control in self.controls.values():
                if control['state'] in ('queued', 'running') and control['action'] not in exclude_actions:
                    control['cancel'] = True

    def revoke(self):
        with self.lock:
            self.epoch += 1
            # 独立保护进程最迟在短租约到期后静默；后台 tick 也会发送明确关闭消息。

    def navigate(self, stop, operation_id):
        goal = NavigateToPose.Goal()
        goal.pose = self._target_pose(stop)
        return self._send_goal(self.action, goal, 'navigate')

    def align(self, stop, operation_id):
        goal = FollowPath.Goal()
        target = self._target_pose(stop)
        goal.path.header = target.header
        goal.path.poses = [target]
        goal.controller_id = 'WorkAlign'
        goal.goal_checker_id = 'work_goal_checker'
        return self._send_goal(self.align_action, goal, 'align')

    def _target_pose(self, stop):
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = self.node.get_clock().now().to_msg()
        target.pose.position.x, target.pose.position.y = stop.x, stop.y
        yaw = math.radians(stop.yaw_deg)
        target.pose.orientation.z, target.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return target

    def _send_goal(self, client, goal, action):
        with self.lock:
            goal_id = uuid.uuid4()
            token = goal_id.hex
            epoch = self.epoch
            data = dict(state='pending', reason='', handle=None, cancel=False, epoch=epoch,
                        terminal_confirmed=False)
            self.goals[token] = data
            if action == 'align' and not client.server_is_ready():
                data.update(state='failed', reason='精对准控制服务未就绪', terminal_confirmed=True)
                return token
            self.navigation_diagnostics = NavigationDiagnostics(token, goal_id.bytes, time.time_ns())
            self.diagnostic_action = action
            try:
                future = client.send_goal_async(goal, goal_uuid=UUID(uuid=list(goal_id.bytes)))
                future.add_done_callback(lambda result: self._accepted(token, result))
            except Exception as error:
                data.update(state='failed', reason=str(error), terminal_confirmed=True)
            return token

    def _accepted(self, token, future):
        with self.lock:
            data = self.goals[token]
            try:
                handle = future.result()
                if not handle.accepted:
                    data.update(state='failed', reason='Nav2 拒绝目标', terminal_confirmed=True)
                    return
                data.update(handle=handle, state='running')
                handle.get_result_async().add_done_callback(lambda result: self._finished(token, result))
                # 取消发生在目标应答之前时，迟到的 accepted 也必须撤掉。
                if data['cancel'] or data['epoch'] != self.epoch:
                    data['cancel'] = True
                    handle.cancel_goal_async()
            except Exception as error:
                data.update(state='failed', reason=str(error))

    def _finished(self, token, future):
        with self.lock:
            data = self.goals[token]
            try:
                status = future.result().status
                state = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled'}.get(status, 'failed')
                if data['cancel'] or data['epoch'] != self.epoch:
                    state = 'canceled'
                reason = ''
                if state == 'canceled':
                    reason = 'Nav2 导航目标已取消'
                elif state == 'failed':
                    detail = (self.navigation_diagnostics.result(token)
                              if self.navigation_diagnostics else '')
                    reason = detail or 'Nav2 中止了导航，本次未收到可关联的故障详情'
                data.update(state=state, reason=reason, terminal_confirmed=True)
                if self.navigation_diagnostics and self.navigation_diagnostics.token == token:
                    self.navigation_diagnostics = None
            except Exception as error:
                data.update(state='failed', reason=str(error))

    def cancel_all(self):
        with self.lock:
            self.epoch += 1
            for data in self.goals.values():
                if not data['terminal_confirmed']:
                    data['cancel'] = True
                    if data['handle'] is not None:
                        data['handle'].cancel_goal_async()

    def cancel_pending(self):
        with self.lock:
            return any(d['cancel'] and not d['terminal_confirmed'] for d in self.goals.values())

    def navigation_result(self, token):
        with self.lock:
            data = self.goals[token]
            return data['state'], data['reason']
