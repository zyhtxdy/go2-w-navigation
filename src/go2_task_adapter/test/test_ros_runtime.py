"""真实 DDS、TF、Nav2 Action、独立租约门控；不创建任何宇树运动请求发布者。"""
import json
import math
import os
import time
import pytest


def test_actual_ros_action_pose_guard_and_adapter_death_without_robot():
    if not os.environ.get('DOG_TASK_API_ROOT'):
        pytest.skip('需要公共 dog-task-api 仓库')
    os.environ['ROS_DOMAIN_ID'] = '183'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    for name in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_AUTOMATIC_DISCOVERY_RANGE'):
        os.environ.pop(name, None)
    import rclpy
    from rclpy.action import ActionServer
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.logging import LoggingSeverity
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.task import Future
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from nav2_msgs.action import NavigateToPose
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.msg import Log
    from std_msgs.msg import Bool, String
    from unitree_go.msg import LowState, SportModeState, WirelessController
    from tf2_ros import TransformBroadcaster
    from go2_task_adapter.adapter import NavigationAdapter
    from go2_task_adapter.guard_node import TaskVelocityGuard
    from go2_task_adapter.public import contract
    from go2_task_adapter.ros_backend import RosBackend
    from support import Map

    rclpy.init()
    executor = SingleThreadedExecutor()
    adapter = publisher = drive = None
    fixture = Node('task_test_nav2_fixture')
    node = Node('task_test_adapter')
    guard = TaskVelocityGuard()
    for item in (fixture, node, guard):
        executor.add_node(item)
    try:
        with pytest.raises(RuntimeError, match='已有任务输出进程'):
            TaskVelocityGuard()
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pose = dict(x=0., y=0., yaw=0.)
        latest_velocity = []
        requests = []
        robot = dict(mode=1, remote=False, moving=False)
        clock = fixture.get_clock()
        tf = TransformBroadcaster(fixture)
        odom_pub = fixture.create_publisher(Odometry, '/odom', 10)
        ready_pub = fixture.create_publisher(Bool, '/offline_localization/ready', durable)
        map_pub = fixture.create_publisher(String, '/offline_map/identity', durable)
        sport_pub = fixture.create_publisher(SportModeState, '/lf/sportmodestate', 1)
        battery_pub = fixture.create_publisher(LowState, '/lf/lowstate', qos_profile_sensor_data)
        remote_pub = fixture.create_publisher(WirelessController, '/wirelesscontroller', 1)
        cmd_pub = fixture.create_publisher(Twist, '/go2/offline/cmd_vel', 1)
        diagnostic_pub = fixture.create_publisher(Log, '/rosout', 10)
        fixture.create_subscription(String, '/go2/task/guard_state', lambda m: None, 1)
        fixture.create_subscription(__import__('geometry_msgs.msg', fromlist=['TwistStamped']).TwistStamped,
            '/go2/task/cmd_vel_sent', lambda m: latest_velocity.append(m.twist.linear.x), 1)
        def on_request(message):
            request = json.loads(message.data)
            requests.append(request)
            if request['api_id'] == 1004:
                robot['mode'] = 6
            elif request['api_id'] == 1005:
                robot['mode'] = 5
            elif request['api_id'] in (1002, 1006):
                robot['mode'] = 1
        fixture.create_subscription(String, '/go2/task/request_preview', on_request, 10)
        loaded = Map()
        loaded.native = dict(map_id='native-id', database_signature={'map.pcd': 'a', 'manifest.csv': 'b'})
        identity = dict(loaded.native, session_id='test-map-session')
        def publish():
            stamp = clock.now().to_msg()
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id, transform.child_frame_id = 'map', 'base_link'
            transform.transform.translation.x, transform.transform.translation.y = pose['x'], pose['y']
            transform.transform.rotation.z, transform.transform.rotation.w = math.sin(pose['yaw']/2), math.cos(pose['yaw']/2)
            tf.sendTransform(transform)
            odom = Odometry()
            odom.header.frame_id, odom.child_frame_id, odom.header.stamp = 'odom', 'base_link', stamp
            odom.pose.pose.orientation.w = 1.
            odom_pub.publish(odom)
            sport = SportModeState()
            sport.stamp.sec, sport.stamp.nanosec = stamp.sec, stamp.nanosec
            sport.mode = robot['mode']
            # 真机回归：趴下后 SDK 仍报平移估计速度，姿态控制不能被它锁死。
            sport.velocity[0] = .1 if robot['moving'] else (.23 if robot['mode'] == 5 else 0.)
            sport_pub.publish(sport)
            remote = WirelessController()
            remote.lx = .5 if robot['remote'] else 0.
            remote_pub.publish(remote)
            ready_pub.publish(Bool(data=True))
            map_pub.publish(String(data=json.dumps(identity)))
            command = Twist()
            command.linear.x = .2
            cmd_pub.publish(command)
        fixture.create_timer(.03, publish)
        holding = [False]
        async def execute(goal):
            if robot.get('abort', False):
                finished = Future()
                sent = False
                def report():
                    nonlocal sent
                    if sent:
                        if not finished.done():
                            finished.set_result(None)
                        return
                    now = time.time_ns()
                    message = Log()
                    message.stamp.sec, message.stamp.nanosec = divmod(now, 1_000_000_000)
                    message.name, message.level = 'planner_server', int(LoggingSeverity.WARN)
                    message.msg = 'GridBased plugin failed to plan calculation: start_footprint_bridges_blocked'
                    diagnostic_pub.publish(message)
                    sent = True
                timer = fixture.create_timer(.10, report)
                try:
                    await finished
                finally:
                    fixture.destroy_timer(timer)
                goal.abort()
                return NavigateToPose.Result()
            target = goal.request.pose.pose
            if not holding[0]:
                pose.update(x=target.position.x, y=target.position.y,
                            yaw=2*math.atan2(target.orientation.z, target.orientation.w))
            goal.succeed()
            return NavigateToPose.Result()
        server = ActionServer(fixture, NavigateToPose, '/navigate_to_pose', execute)
        def active(request, response):
            response.current_state.id = 3
            response.current_state.label = 'active'
            return response
        lifecycle_services = [fixture.create_service(GetState, '/' + name + '/get_state', active)
                              for name in ('bt_navigator', 'planner_server', 'controller_server')]
        backend = RosBackend(node, loaded)
        adapter = NavigationAdapter(loaded, backend)
        lease_sequence = [0]
        def step():
            executor.spin_once(timeout_sec=.015)
            lease_sequence[0] += 1
            adapter.renew_lease('test-session', lease_sequence[0])
            adapter.tick()
            if drive is not None:
                observed = backend.snapshot()
                drive.on_state(dict(server_epoch='test-http-epoch', revision=lease_sequence[0],
                    manual=dict(state='active' if observed['control_owner'] == 'manual' else 'idle',
                                source=observed['manual_source'])))
        def wait(predicate, seconds=8.):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                step()
                if predicate():
                    return
            raise AssertionError(str(dict(snapshot=backend.snapshot(),
                operations={key:(op.status,op.reason) for key,op in adapter.operations.items()},
                controls=backend.controls, authority=guard.authority.result)))
        wait(lambda: backend.snapshot()['healthy'] and backend.snapshot()['chassis_still'])
        assert adapter.observe(0).battery_percent is None
        battery = LowState()
        battery.bms_state.soc = 77
        battery_pub.publish(battery)
        wait(lambda: adapter.observe(0).battery_percent == 77)
        backend.battery_at -= 3.1
        step()
        assert adapter.observe(0).battery_percent is None
        battery.bms_state.soc = 0
        battery_pub.publish(battery)
        wait(lambda: adapter.observe(0).battery_percent == 0)
        battery.bms_state.soc = 255
        battery_pub.publish(battery)
        wait(lambda: adapter.observe(0).battery_percent is None)
        # 构造输出进程和运行导航都没有运动请求发布者。
        assert fixture.count_publishers('/api/sport/request') == 0
        adapter.prepare_begin(contract.PrepareRequest(loaded.map_id),
                              contract.Context('test-session', 1, 'prepare', None))
        wait(lambda: adapter.poll('prepare', 0).status == 'succeeded')
        adapter.drive_begin([contract.Stop(0, 1., 0., 0., 'stop', 'forward')], .3,
            contract.Context('test-session', 2, 'drive', adapter.baseline))
        wait(lambda: adapter.poll('drive', 0).status == 'succeeded')
        assert adapter.poll('drive', 0).result['arrived_index'] == 0
        assert backend.snapshot()['output_silenced']
        robot['abort'] = True
        adapter.drive_begin([contract.Stop(0, 1.5, 0., 0., 'stop', 'forward')], .3,
            contract.Context('test-session', 2, 'blocked', adapter.baseline))
        wait(lambda: adapter.poll('blocked', 0).status == 'failed')
        assert '当前位置接入可通行地面' in adapter.poll('blocked', 0).errors[0].message
        robot['abort'] = False
        original_identity = adapter.baseline
        adapter.takeover_begin(contract.Context('test-session', 3, 'take', original_identity))
        wait(lambda: adapter.poll('take', 0).status == 'succeeded')
        assert guard.authority.owner == 'manual' and guard.authority.source == 'sdk'
        # 使用公共网页原版 SDK 按键类和本组发布器，实际通过 DDS 到独立输出进程。
        import importlib
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(os.environ['DOG_TASK_API_ROOT']) / 'client'))
        sdk = importlib.import_module('sdk_drive')
        from go2_task_adapter.web import GuardedSdkPublisher
        publisher = GuardedSdkPublisher()
        drive = sdk.SdkDrive(publisher.publish)
        drive.on_connection(True)
        drive.start()
        wait(lambda: publisher.state.get('manual_source') == 'sdk')
        step()
        drive.hold(dict(dir='forward', vx=.2, vy=.1, wz=.2, press='forward-press', seq=0))
        wait(lambda: any(r['source']=='manual' and r['api_id']==1008 for r in requests))
        assert guard.manual_command.active
        drive.release(press='forward-press')
        wait(lambda: not guard.manual_command.active and guard.manual_command.stops_left == 0)
        with pytest.raises(sdk.Refused):
            drive.hold(dict(dir='forward', vx=.2, vy=.1, wz=.2, press='forward-press', seq=1))
        old_ticket = guard.authority.ticket
        drive.prepare_handback()
        adapter.handback_begin(contract.Context('test-session', 4, 'back', original_identity))
        wait(lambda: adapter.poll('back', 0).status == 'succeeded')
        assert adapter.baseline == original_identity and adapter.prepared
        assert not guard.lease.enabled
        count = len(requests)
        guard.on_manual(String(data=json.dumps(dict(instance_id=guard.lease.instance_id, ticket=old_ticket,
            sequence=time.monotonic_ns()+1000, sent_at=time.monotonic(), api_id=1008,
            parameter='{"x":0.2,"y":0.0,"z":0.0}'))))
        for _ in range(10):
            step()
        assert not any(r['api_id']==1008 for r in requests[count:])
        adapter.takeover_begin(contract.Context('test-session', 5, 'take-again', original_identity))
        wait(lambda: adapter.poll('take-again', 0).status == 'succeeded')
        # handback 后公共 SDK 类需要新的 active 状态与新的按住；本模拟状态会在 step 中提供。
        drive.on_state(dict(server_epoch='test-http-epoch', revision=100000,
                            manual=dict(state='idle', source=None)))
        step()
        drive.hold(dict(dir='turn_left', vx=.2, vy=.1, wz=.2, press='turn-press', seq=0))
        wait(lambda: guard.manual_command.active)
        ticket = guard.authority.ticket
        guard.control_deadline = time.monotonic() - 1.
        guard.tick()
        assert guard.authority.manual_fenced and guard.authority.ticket != ticket
        wait(lambda: guard.manual_command.stops_left == 0)
        count = len(requests)
        for _ in range(15):
            step()
        assert not any(r['api_id']==1008 for r in requests[count:])
        drive.prepare_handback()
        adapter.handback_begin(contract.Context('test-session', 9, 'recover-back', original_identity))
        wait(lambda: adapter.poll('recover-back', 0).status == 'succeeded')
        adapter.takeover_begin(contract.Context('test-session', 10, 'recover-take', original_identity))
        wait(lambda: adapter.poll('recover-take', 0).status == 'succeeded')
        drive.on_state(dict(server_epoch='test-http-epoch', revision=100000,
                            manual=dict(state='idle', source=None)))
        step()
        drive.hold(dict(dir='turn_left', vx=.2, vy=.1, wz=.2, press='new-turn-press', seq=0))
        wait(lambda: guard.manual_command.active)
        robot['remote'] = True
        wait(lambda: guard.authority.source == 'remote')
        count = len(requests)
        for _ in range(15):
            step()
        assert len(requests) == count  # 遥控器持权后，零速和 StopMove 也不能抢发。
        robot['remote'] = False
        adapter.handback_begin(contract.Context('test-session', 6, 'remote-back', original_identity))
        wait(lambda: adapter.poll('remote-back', 0).status == 'succeeded')
        adapter.takeover_begin(contract.Context('test-session', 11, 'sdk-pose-take', original_identity))
        wait(lambda: adapter.poll('sdk-pose-take', 0).status == 'succeeded')
        robot['moving'] = True
        wait(lambda: not guard.body_sample(time.monotonic())['still'])
        count = len(requests)
        drive.posture(dict(target='lie'))
        wait(lambda: guard.manual_posture_pending is not None)
        for _ in range(20):
            step()
        assert not any(r['api_id'] in (1004,1005) for r in requests[count:])
        robot['moving'] = False
        wait(lambda: robot['mode']==5 and guard.manual_posture is not None and
                     guard.manual_posture.status == 'succeeded')
        assert not guard.body_sample(time.monotonic())['still']
        drive.posture(dict(target='stand'))
        wait(lambda: robot['mode']==1 and guard.manual_posture is not None and
                     guard.manual_posture.status == 'succeeded')
        drive.prepare_handback()
        adapter.handback_begin(contract.Context('test-session', 12, 'sdk-pose-back', None))
        wait(lambda: adapter.poll('sdk-pose-back', 0).status == 'succeeded')
        assert not adapter.prepared  # 人工改变姿态后，不能沿用之前的准备资格。
        drive.close()
        drive = None
        publisher.close()
        publisher = None
        adapter.posture_begin('lie', contract.Context('test-session', 7, 'lie', None))
        wait(lambda: adapter.poll('lie', 0).status == 'succeeded')
        assert backend.snapshot()['posture'] == 'lying'
        assert backend.snapshot()['chassis_still'] is False
        assert [r['api_id'] for r in requests if r['source']=='posture'][-2:] == [1004,1005]
        adapter.posture_begin('stand', contract.Context('test-session', 8, 'stand', None))
        wait(lambda: adapter.poll('stand', 0).status == 'succeeded')
        assert backend.snapshot()['posture'] == 'standing' and not adapter.prepared
        assert fixture.count_publishers('/api/sport/request') == 0
        # 用一个不发送 Nav2 目标的操作直接验证独立进程：适配器冻结，不会靠 ROS 速度流续命。
        for n in range(20):
            backend.send_lease(dict(adapter_epoch=adapter.epoch, operation_id='watchdog-test', enabled=True,
                sequence=adapter.lease_counter + n + 1, sent_at=time.monotonic(), valid_for=.4, vx_max=.3))
            until = time.monotonic() + .02
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=.005)
        assert guard.lease.enabled
        before = time.monotonic()
        while time.monotonic() - before < .75:
            executor.spin_once(timeout_sec=.01)
        assert not guard.lease.enabled
        assert guard.command.stops_left == 0 and not guard.command.active
        assert latest_velocity and any(value > 0 for value in latest_velocity)
        assert fixture.count_publishers('/api/sport/request') == 0
        server.destroy()
    finally:
        if drive is not None:
            drive.close()
        if publisher is not None:
            publisher.close()
        if adapter:
            adapter.close()
        guard.close()
        executor.shutdown()
        for item in (fixture, node, guard):
            item.destroy_node()
        rclpy.shutdown()
