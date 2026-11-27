"""仅任务入口使用的独立速度桥接；正常导航的桥接与参数保持原样。"""
import json
import fcntl
import math
import os
import signal
import time
import uuid
import tempfile
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

from go2_cmd_vel_bridge.command import CommandGate, MOVE_API_ID, planar_velocity
from go2_cmd_vel_bridge.compensation import ForwardCompensation, AngularCompensation
from go2_task_adapter.lease import LeaseGate
from go2_task_adapter.authority import (
    ControlAuthority, PostureFeedback, PostureRun, POSTURE_APIS, posture_can_start, posture_for_mode,
)


class TaskVelocityGuard(Node):
    def __init__(self):
        # 私有控制话题在同一 DDS 域内唯一；第二份任务入口不能先创建输出发布者再失败。
        lock_path = Path(tempfile.gettempdir()) / ('go2-task-output-domain-' + os.environ.get('ROS_DOMAIN_ID', '0') + '.lock')
        self.instance_lock = lock_path.open('a')
        try:
            fcntl.flock(self.instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.instance_lock.close()
            raise RuntimeError('同一 ROS_DOMAIN_ID 已有任务输出进程，请使用原入口或先退出旧入口')
        super().__init__('task_velocity_guard')
        defaults = dict(physical_commands=False, input_topic='/go2/offline/cmd_vel',
                        request_topic='/api/sport/request', odom_topic='/odom',
                        ready_topic='/offline_localization/ready',
                        estop_topic='/go2/nav/estop', publish_rate=20., command_timeout=.3,
                        stop_repetitions=3,
                        forward_compensation_enabled=True, angular_compensation_enabled=True,
                        forward_compensation_gain=1.111443, forward_compensation_offset=.059202,
                        forward_compensation_blend_speed=.05, forward_compensation_max_command=.70,
                        angular_compensation_gain=.882380, angular_compensation_offset=.025898,
                        angular_compensation_blend_speed=.05, angular_compensation_max_speed=.40,
                        manual_control=True, posture_control=True, state_dir='',
                        sportmodestate_topic='/lf/sportmodestate', remote_topic='/wirelesscontroller')
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.physical = self.get_parameter('physical_commands').value
        if self.physical and self.get_parameter('use_sim_time').value:
            raise ValueError('回放时间禁止实际底盘输出')
        self.lease = LeaseGate()
        value = lambda key: self.get_parameter(key).value
        self.manual_enabled, self.posture_enabled = value('manual_control'), value('posture_control')
        self.authority = ControlAuthority(str(Path(value('state_dir')) / 'authority.json') if value('state_dir') else '')
        self.manual_command = CommandGate(enabled=True)
        self.manual_posture = None
        self.manual_posture_pending = None
        self.manual_sequence = -1
        self.control_sequence = -1
        self.control_deadline = 0.
        self.mode = None
        self.sport_at = -math.inf
        self.sport_sequence = 0
        self.sport_stamp = None
        self.posture_feedback = PostureFeedback()
        self.still_since = None
        self.remote_received_at = -math.inf
        self.command = CommandGate(enabled=False, timeout=value('command_timeout'),
            stop_repetitions=value('stop_repetitions'),
            compensation=ForwardCompensation(enabled=value('forward_compensation_enabled'),
                gain=value('forward_compensation_gain'), offset=value('forward_compensation_offset'),
                blend_speed=value('forward_compensation_blend_speed'),
                max_command=value('forward_compensation_max_command')),
            angular_compensation=AngularCompensation(enabled=value('angular_compensation_enabled'),
                gain=value('angular_compensation_gain'), offset=value('angular_compensation_offset'),
                blend_speed=value('angular_compensation_blend_speed'), max_speed=value('angular_compensation_max_speed')))
        self.ready_at = self.odom_at = -math.inf
        self.ready = False
        self.still = False
        self.estopped = False
        self.sample = 0
        self.reason = '等待任务授权'
        qos = QoSProfile(depth=1, lifespan=Duration(seconds=.5))
        self.state_pub = self.create_publisher(String, '/go2/task/guard_state', qos)
        self.preview_pub = self.create_publisher(TwistStamped, '/go2/task/cmd_vel_sent', qos)
        self.request_preview = self.create_publisher(String, '/go2/task/request_preview', qos)
        self.request_pub = None
        if self.physical:
            from unitree_api.msg import Request
            self.request_type = Request
            self.request_pub = self.create_publisher(Request, self.get_parameter('request_topic').value, qos)
        self.create_subscription(String, '/go2/task/lease', self.on_lease, qos)
        self.create_subscription(String, '/go2/task/control', self.on_control, qos)
        self.create_subscription(String, '/go2/task/manual_request', self.on_manual, qos)
        self.create_subscription(Twist, self.get_parameter('input_topic').value, self.on_command, qos)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, self.get_parameter('ready_topic').value, self.on_ready, 1)
        self.create_subscription(Bool, '/go2/task/estop', self.on_estop, 1)
        from unitree_go.msg import SportModeState, WirelessController
        self.create_subscription(SportModeState, value('sportmodestate_topic'), self.on_sport, qos_profile_sensor_data)
        self.create_subscription(WirelessController, value('remote_topic'), self.on_remote, qos_profile_sensor_data)
        if value('estop_topic') != '/go2/task/estop':
            self.create_subscription(Bool, value('estop_topic'), self.on_estop, 1)
        rate = value('publish_rate')
        if not math.isfinite(rate) or not 1 <= rate <= 100:
            raise ValueError('publish_rate 必须在 1 到 100 Hz 之间')
        self.timer = self.create_timer(1. / rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('任务独立输出：' + ('真实底盘' if self.physical else '仅预览，不创建运动请求发布者'))

    def on_lease(self, message):
        try:
            data = json.loads(message.data)
            if isinstance(data, dict) and data.get('enabled') and not self.authority.autonomous_allowed:
                return
            previous_epoch = self.lease.epoch
            if self.lease.accept(data, time.monotonic()):
                self.control_deadline = (data['sent_at'] + data['valid_for']
                                         if data.get('server_alive', True) else 0.)
                if previous_epoch != self.lease.epoch:
                    self.control_sequence = -1
                if previous_epoch is not None and previous_epoch != self.lease.epoch:
                    self.authority.ticket = uuid.uuid4().hex
                    self.authority.manual_fenced = self.authority.owner == 'manual'
                    self.manual_command.stop()
                    if self.authority.current:
                        self.authority.cancel(self.authority.current['request_id'], '适配器进程已经改变')
        except (ValueError, TypeError, OverflowError):
            self.lease.revoke()
        if not self.lease.allowed(time.monotonic()):
            self.command.set_enabled(False)

    def on_ready(self, message):
        self.ready, self.ready_at = message.data, time.monotonic()

    def on_odom(self, message):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        values = (message.twist.twist.linear.x, message.twist.twist.linear.y,
                  message.twist.twist.angular.z)
        if (not all(math.isfinite(v) for v in values) or not 0 <= now - stamp < .6):
            self.odom_at = -math.inf
            return
        self.odom_at = time.monotonic()
        self.still = math.hypot(*values[:2]) < .025 and abs(values[2]) < .035

    def on_estop(self, message):
        self.estopped = message.data
        if self.estopped:
            self.lease.revoke()
            self.manual_command.stop()
            if self.authority.current:
                self.authority.cancel(self.authority.current['request_id'], '软件停车')
            self.manual_posture = None
            self.manual_posture_pending = None

    def on_sport(self, message):
        now = time.monotonic()
        values = (*message.velocity, *message.imu_state.gyroscope, message.yaw_speed)
        if len(values) != 7 or not all(math.isfinite(v) for v in values):
            self.sport_at = -math.inf
            self.posture_feedback.since = None
            return
        stamp = message.stamp.sec * 1000000000 + message.stamp.nanosec
        if stamp and self.sport_stamp is not None and stamp <= self.sport_stamp:
            return
        if stamp:
            self.sport_stamp = stamp
        gap = now - self.sport_at
        self.sport_at, self.mode = now, int(message.mode)
        self.sport_sequence += 1
        self.posture_feedback.update(self.mode, self.sport_sequence, now,
                                     message.imu_state.gyroscope, message.yaw_speed)
        still = (math.sqrt(sum(v*v for v in message.velocity)) < .025 and
                 math.sqrt(sum(v*v for v in message.imu_state.gyroscope)) < .10 and
                 abs(message.yaw_speed) < .035)
        self.still_since = ((now if self.still_since is None or gap >= .6 else self.still_since)
                            if still else None)

    @staticmethod
    def silence(command):
        """实体遥控器接走之后完全静默，不能补 StopMove 抢权。"""
        command.stop()
        command.stops_left = 0

    def on_remote(self, message):
        now = time.monotonic()
        axes = (message.lx, message.ly, message.rx, message.ry)
        if not all(math.isfinite(value) for value in axes):
            return
        self.remote_received_at = now
        active = any(abs(value) > .1 for value in axes) or bool(message.keys)
        if self.authority.remote(active, now):
            self.lease.revoke()
            self.silence(self.command)
            self.silence(self.manual_command)
            self.manual_posture = None
            self.manual_posture_pending = None

    def body_sample(self, now):
        fresh = now - self.sport_at < .6
        return dict(sequence=self.sport_sequence, fresh=fresh, mode=self.mode,
                    posture_settled=fresh and self.posture_feedback.settled(now),
                    still=fresh and self.still_since is not None and now - self.still_since >= .4)

    def on_control(self, message):
        try:
            data = json.loads(message.data)
            now = time.monotonic()
            if (not isinstance(data, dict) or data.get('instance_id') != self.lease.instance_id or
                    data.get('adapter_epoch') != self.lease.epoch or
                    type(data.get('sequence')) is not int or data['sequence'] <= self.control_sequence or
                    type(data.get('sent_at')) not in (int, float) or
                    not 0 <= now - data['sent_at'] < .4 or now >= self.control_deadline or
                    not isinstance(data.get('request_id'), str) or not data['request_id']):
                return
            self.control_sequence = data['sequence']
            action = data.get('action')
            if action == 'cancel':
                self.authority.cancel(data['request_id'])
                return
            if action in ('takeover', 'handback') and not self.manual_enabled:
                return
            if action == 'posture' and not self.posture_enabled:
                return
            if self.estopped:
                return
            known = (data['request_id'] in self.authority.ledger or
                     (self.authority.current is not None and self.authority.current['request_id'] == data['request_id']))
            if (self.authority.request(data['request_id'], action, data.get('target'), self.body_sample(now), now)
                    and not known):
                self.lease.revoke()
                self.command.set_enabled(False)
                if action == 'handback':
                    self.manual_posture = None
                    self.manual_posture_pending = None
        except (ValueError, TypeError, OverflowError):
            return

    def on_manual(self, message):
        try:
            data = json.loads(message.data)
            now = time.monotonic()
            if (not self.manual_enabled or self.authority.owner != 'manual' or self.authority.source != 'sdk' or
                    data.get('instance_id') != self.lease.instance_id or data.get('ticket') != self.authority.ticket or
                    type(data.get('sequence')) is not int or data['sequence'] <= self.manual_sequence or
                    type(data.get('sent_at')) not in (int, float) or not 0 <= now - data['sent_at'] < .3 or
                    type(data.get('api_id')) is not int):
                return
            self.manual_sequence = data['sequence']
            api = data['api_id']
            if api == 1003:
                self.manual_command.stop()
                self.manual_posture = None
                self.manual_posture_pending = None
                return
            if (self.authority.manual_fenced or self.estopped or now >= self.control_deadline or
                    not self.body_sample(now)['fresh']):
                return
            if api == MOVE_API_ID:
                if (self.manual_posture_pending is not None or
                        (self.manual_posture is not None and self.manual_posture.status == 'running')):
                    return
                if self.mode not in (0, 1, 3):
                    return
                parameter = json.loads(data['parameter'])
                if set(parameter) != {'x', 'y', 'z'} or any(type(v) not in (float, int) for v in parameter.values()):
                    return
                self.manual_command.receive((parameter['x'], parameter['y'], 0., 0., 0., parameter['z']), now)
            elif api in POSTURE_APIS and self.posture_enabled:
                target = 'lie' if api in (1004, 1005) else 'stand'
                if self.manual_posture_pending is not None and self.manual_posture_pending['target'] == target:
                    return
                # 原版 SDK 页会在 2s 后再发 1005；本组执行器已按反馈安排该步骤，不能重复开一轮。
                if self.manual_posture is not None and self.manual_posture.target == target:
                    if (self.manual_posture.status == 'running' or
                            posture_for_mode(self.mode) == ('lying' if target == 'lie' else 'standing')):
                        return
                self.manual_command.stop()
                self.manual_posture = None
                self.manual_posture_pending = dict(target=target, sequence=self.sport_sequence, started=now)
        except (ValueError, TypeError, KeyError, OverflowError, AttributeError):
            return

    def inputs_good(self, now):
        return (self.authority.autonomous_allowed and self.ready and now - self.ready_at < .6 and
                now - self.odom_at < .6 and not self.estopped and
                (not (self.manual_enabled or self.posture_enabled) or
                 (self.body_sample(now)['fresh'] and self.mode in (0, 1, 3))))

    def on_command(self, message):
        now = time.monotonic()
        if not self.lease.allowed(now) or not self.inputs_good(now):
            return
        try:
            values = planar_velocity((message.linear.x, message.linear.y, message.linear.z,
                                      message.angular.x, message.angular.y, message.angular.z))
            # 本版只接前进行驶；限速针对导航期望速度，补偿仍由原桥接算法计算。
            vx = max(0., min(self.lease.vx_max, values[0]))
            wz = max(-.6, min(.6, values[2]))
            self.command.enabled = True
            self.command.receive((vx, 0., 0., 0., 0., wz), now)
        except (TypeError, ValueError, OverflowError):
            self.lease.revoke()
            self.command.set_enabled(False)

    def emit(self, output, source, velocity=None):
        if output is not None:
            self.request_preview.publish(String(data=json.dumps(dict(
                api_id=output[0], parameter=output[1], source=source, sent_at=time.monotonic()))))
            if self.request_pub is not None:
                request = self.request_type()
                request.header.identity.id = time.time_ns()
                request.header.identity.api_id, request.parameter = output
                request.header.policy.noreply = True
                self.request_pub.publish(request)
            values = velocity if output[0] == MOVE_API_ID else (0., 0., 0.)
            preview = TwistStamped()
            preview.header.stamp = self.get_clock().now().to_msg()
            preview.header.frame_id = 'base_link'
            preview.twist.linear.x, preview.twist.linear.y, preview.twist.angular.z = values
            self.preview_pub.publish(preview)

    def tick(self):
        now = time.monotonic()
        sample = self.body_sample(now)
        if not self.lease.allowed(now) or not self.inputs_good(now):
            self.lease.revoke()
            self.command.set_enabled(False)
        if self.authority.owner == 'manual' and self.authority.source == 'remote':
            self.silence(self.command)
            self.silence(self.manual_command)
        self.emit(self.command.tick(now), 'autonomy', self.command.velocity)
        if (self.authority.owner != 'manual' or self.authority.source != 'sdk' or
                now >= self.control_deadline or not sample['fresh'] or self.mode not in (0, 1, 3) or self.estopped):
            self.manual_command.stop()
        if now >= self.control_deadline or not sample['fresh'] or self.estopped:
            self.authority.fence_sdk()
        if self.authority.source != 'remote':
            self.emit(self.manual_command.tick(now), 'manual', self.manual_command.velocity)
        autonomous_silent = not self.command.active and self.command.stops_left == 0
        manual_silent = not self.manual_command.active and self.manual_command.stops_left == 0
        if self.authority.current and now >= self.control_deadline:
            self.authority.cancel(self.authority.current['request_id'], '执行租约过期，停止后续动作')
        api = self.authority.tick(now, sample, autonomous_silent, manual_silent)
        if api is not None:
            self.emit((api, ''), 'posture')
        if self.manual_posture_pending is not None:
            pending = self.manual_posture_pending
            if (self.authority.owner != 'manual' or self.authority.source != 'sdk' or
                    self.authority.manual_fenced or now >= self.control_deadline or self.estopped):
                self.manual_posture_pending = None
            elif now - pending['started'] > 5.:
                self.manual_posture_pending = None
                self.authority.fence_sdk()
            elif (manual_silent and sample['fresh'] and posture_can_start(sample) and
                  sample['sequence'] > pending['sequence']):
                self.manual_posture = PostureRun(pending['target'], self.mode, self.sport_sequence, now)
                self.manual_posture_pending = None
        if self.manual_posture is not None:
            if (self.authority.owner != 'manual' or self.authority.source != 'sdk' or
                    self.authority.manual_fenced or now >= self.control_deadline or self.estopped):
                self.manual_posture = None
            elif manual_silent:
                api = self.manual_posture.tick(now, self.mode, self.sport_sequence, sample['fresh'])
                if api is not None:
                    self.emit((api, ''), 'manual_posture')
                if self.manual_posture.status == 'failed':
                    self.authority.fence_sdk()
        self.sample += 1
        pose_running = self.authority.current is not None and self.authority.current['action'] == 'posture'
        state = dict(instance_id=self.lease.instance_id, adapter_epoch=self.lease.epoch,
                     operation_id=self.lease.operation_id, armed=self.lease.enabled,
                     sample_seq=self.sample, sent_at=now, physical_commands=self.physical,
                     execution_revoked=not self.lease.enabled,
                     output_silenced=(not self.lease.enabled and autonomous_silent and not pose_running),
                     estopped=self.estopped, control_owner=self.authority.owner,
                     manual_source=self.authority.source, manual_ticket=self.authority.ticket,
                     manual_fenced=self.authority.manual_fenced, control_result=self.authority.result,
                     control_live=now < self.control_deadline and not self.estopped,
                     sport_sequence=self.sport_sequence, sport_age=min(1e9, max(0., now-self.sport_at)),
                     chassis_still=sample['still'] if sample['fresh'] else None,
                     posture_settled=sample['posture_settled'],
                     posture=posture_for_mode(self.mode) if sample['fresh'] else 'unknown', mode=self.mode,
                     manual_control=self.manual_enabled, posture_control=self.posture_enabled)
        self.state_pub.publish(String(data=json.dumps(state, allow_nan=False)))

    def close(self):
        self.lease.revoke()
        self.command.set_enabled(False)
        # 从未授权或已经静默的进程退出，不补发停止去抢占人工控制。
        while self.command.stops_left:
            self.tick()
        if self.authority.source == 'sdk':
            self.manual_command.stop()
            while self.manual_command.stops_left:
                self.emit(self.manual_command.tick(time.monotonic()), 'manual_shutdown')

    def destroy_node(self):
        try:
            return super().destroy_node()
        finally:
            self.instance_lock.close()


def main():
    from rclpy.signals import SignalHandlerOptions
    interrupted = False
    def interrupt(*_):
        nonlocal interrupted
        # 终端和 ros2 launch 都可能转发 SIGINT；第二次信号不能打断停车与资源清理。
        if interrupted:
            return
        interrupted = True
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = TaskVelocityGuard()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
