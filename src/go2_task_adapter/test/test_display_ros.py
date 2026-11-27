"""隔离域内真实DDS→TF→展示HTTP→原版网页代理；不创建控制出口。"""
import importlib
import json
import math
import os
import struct
import sys
import threading
import time
from array import array
from pathlib import Path

import pytest


def test_ros_display_http_proxy_transform_expiry_and_localization_loss():
    if not os.environ.get('DOG_TASK_API_ROOT'):
        pytest.skip('需要公共任务仓')
    os.environ.update(ROS_DOMAIN_ID='185', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
        os.environ.pop(key, None)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import TransformStamped
    from nav2_msgs.msg import Costmap
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool, String
    from tf2_ros import StaticTransformBroadcaster
    from go2_task_adapter.display_node import DisplayNode, public_display
    protocol = public_display()
    sys.path.insert(0, str(Path(os.environ['DOG_TASK_API_ROOT'])/'client'))
    console = importlib.import_module('console_server')
    latest = protocol.Latest(2., 2., 8000, local_max_age_s=2.)
    rclpy.init()
    node = DisplayNode(latest, 'test-map')
    fixture = rclpy.create_node('display_readonly_fixture')
    executor = SingleThreadedExecutor()
    executor.add_node(node); executor.add_node(fixture)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    identity = fixture.create_publisher(String, '/offline_map/identity', qos)
    ready = fixture.create_publisher(Bool, '/offline_localization/localization_available', qos)
    grid = fixture.create_publisher(Costmap, '/local_costmap/costmap_raw', 1)
    points = fixture.create_publisher(PointCloud2, '/cloud_registered_body', 1)
    tf = StaticTransformBroadcaster(fixture)
    transform = TransformStamped()
    transform.header.frame_id = 'map'; transform.child_frame_id = 'display_test_odom'
    transform.transform.translation.x = 10.; transform.transform.translation.y = 20.
    transform.transform.rotation.z = math.sin(math.pi/4); transform.transform.rotation.w = math.cos(math.pi/4)
    tf.sendTransform(transform)
    http = protocol.make_http(latest, '127.0.0.1', 0)
    proxy = console.make_server('http://127.0.0.1:1/api/v1', 'unused-display-test',
                                port=0, display_url=f'http://127.0.0.1:{http.server_port}')
    threads = [threading.Thread(target=s.serve_forever, daemon=True) for s in (http, proxy)]
    for t in threads: t.start()
    def get(path):
        c = http_module.HTTPConnection('127.0.0.1', proxy.server_port, timeout=2.)
        c.request('GET', path); response=c.getresponse(); data=response.read(); c.close()
        return response.status, data
    # 名字http留给运行的展示服务器。
    import http.client as http_module
    def sample(frame='display_test_odom'):
        stamp=fixture.get_clock().now().to_msg()
        m=Costmap(); m.header.stamp=stamp; m.header.frame_id=frame
        m.metadata.size_x=3; m.metadata.size_y=1; m.metadata.resolution=.1
        m.metadata.origin.position.x=2.; m.metadata.origin.position.y=3.; m.metadata.origin.orientation.w=1.
        m.data=array('B', [254,253,0])
        p=PointCloud2(); p.header=m.header; p.height=1; p.width=1
        p.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate('xyz')]
        p.point_step=p.row_step=12; p.data=struct.pack('<fff',1,2,3)
        return m,p
    def spin_for(seconds, feed=True, map_id='test-map', localized=True, messages=None):
        until=time.monotonic()+seconds; next_feed=0.
        while time.monotonic()<until:
            if time.monotonic()>next_feed:
                identity.publish(String(data=json.dumps(dict(map_id=map_id))))
                ready.publish(Bool(data=localized))
                if feed:
                    m,p=messages if messages is not None else sample()
                    grid.publish(m); points.publish(p)
                next_feed=time.monotonic()+.1
            executor.spin_once(timeout_sec=.02)
    try:
        spin_for(2.)
        code,body=get('/display/obstacles.json'); assert code==200, latest.status_view()
        g=json.loads(body); assert g['obstacle_cells']==1 and g['frame']=='map'
        assert g['origin']==pytest.approx([7,22,math.pi/2])
        code,body=get('/display/local_costmap.json'); assert code==200
        assert json.loads(body)['inscribed_cells']==1
        code,body=get('/display/points.bin'); assert code==200
        assert struct.unpack('<fff',body)==pytest.approx([8,21,3])
        code,body=get('/display/status'); assert code==200 and json.loads(body)['nav_status']['readonly']
        assert latest.cost_view('costmap') is None  # 不把A*的占位图冒充真实全局图。
        # 最新一帧的TF尚未到达时，可以展示队列中较早、对应戳TF可用的帧。
        older_grid,older_points=sample()
        newer_grid,newer_points=sample('missing_tf')
        node.receive('points',older_points); node.receive('points',newer_points)
        node.tick()
        assert latest.points_bytes() is not None
        assert node.published['points']==older_points.header.stamp.sec*1000000000+older_points.header.stamp.nanosec
        names=[n for n,ns in node.get_node_names_and_namespaces()]
        assert 'go2_task_display' in names
        # 展示节点只有rclpy默认的日志/参数发布，不可能发布控制、目标或TF。
        pubs=node.get_publisher_names_and_types_by_node(node.get_name(),node.get_namespace())
        assert {name for name,types in pubs} <= {'/rosout','/parameter_events'}
        spin_for(.7, localized=False)
        assert get('/display/obstacles.json')[0]==204 and get('/display/points.bin')[0]==204
        spin_for(.7)
        assert get('/display/obstacles.json')[0]==200
        spin_for(.7,map_id='other-map')
        assert get('/display/local_costmap.json')[0]==204
        spin_for(.7)
        frozen=sample()
        spin_for(2.7,messages=frozen)  # 新接收但时间戳重复，不能续期。
        assert get('/display/obstacles.json')[0]==204
        assert get('/display/points.bin')[0]==204
        spin_for(.7,messages=sample('missing_tf'))
        assert get('/display/local_costmap.json')[0]==204
        spin_for(.7)
        assert get('/display/obstacles.json')[0]==200
        spin_for(2.7,feed=False)
        assert get('/display/obstacles.json')[0]==204
    finally:
        for server in (proxy,http): server.shutdown(); server.server_close()
        for t in threads: t.join(timeout=2.)
        executor.shutdown(); node.destroy_node(); fixture.destroy_node(); rclpy.shutdown()
