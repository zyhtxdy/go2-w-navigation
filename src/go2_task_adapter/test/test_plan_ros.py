"""真实ROS路径到原版网页代理；覆盖新目标、取消、定位失效及TF。"""
import http.client
import importlib
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

import pytest


@pytest.mark.parametrize('topic', ['/plan', '/tracking_path'])
def test_actual_plan_is_transformed_served_and_cleared_after_goal_changes(topic):
    if not os.environ.get('DOG_TASK_API_ROOT'):pytest.skip('需要公共任务仓')
    os.environ.update(ROS_DOMAIN_ID='190',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for k in ('CYCLONEDDS_URI','ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(k,None)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from nav_msgs.msg import Path as NavPath, Odometry
    from geometry_msgs.msg import PoseStamped,TransformStamped
    from std_msgs.msg import String,Bool
    from action_msgs.msg import GoalStatusArray,GoalStatus
    from tf2_ros import StaticTransformBroadcaster
    from go2_task_adapter.display_node import DisplayNode,make_display_http,public_display
    from go2_task_adapter.web_assets import make_web_server
    protocol=public_display()
    sys.path.insert(0,str(Path(os.environ['DOG_TASK_API_ROOT'])/'client'))
    console=importlib.import_module('console_server')
    rclpy.init();node=DisplayNode(protocol.Latest(2.,2.,8000),'map-test',
                                 parameter_overrides=[Parameter('path_topic', value=topic)])
    fixture=rclpy.create_node('path_display_fixture');executor=SingleThreadedExecutor()
    executor.add_node(node);executor.add_node(fixture)
    durable=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    identity=fixture.create_publisher(String,'/offline_map/identity',durable)
    localized=fixture.create_publisher(Bool,'/offline_localization/localization_available',durable)
    odom=fixture.create_publisher(Odometry,'/odom',1)
    status=fixture.create_publisher(GoalStatusArray,'/navigate_to_pose/_action/status',durable)
    path=fixture.create_publisher(NavPath,topic,durable if topic == '/tracking_path' else 1)
    tf=StaticTransformBroadcaster(fixture)
    tr=TransformStamped();tr.header.frame_id='map';tr.child_frame_id='plan_test_odom'
    tr.transform.translation.x=10.;tr.transform.translation.y=20.
    tr.transform.rotation.z=math.sin(math.pi/4);tr.transform.rotation.w=math.cos(math.pi/4);tf.sendTransform(tr)
    display=make_display_http(node.latest,node.plan,'127.0.0.1',0,protocol)
    web=make_web_server(console,'http://127.0.0.1:1/api/v1','unused-plan-test',
                        port=0,display_url=f'http://127.0.0.1:{display.server_port}')
    servers=[display,web];threads=[threading.Thread(target=s.serve_forever,daemon=True) for s in servers]
    for t in threads:t.start()
    def spin(seconds,loc=True,feed_odom=True):
        end=time.monotonic()+seconds;at=0
        while time.monotonic()<end:
            if time.monotonic()>=at:
                identity.publish(String(data=json.dumps(dict(map_id='map-test'))));localized.publish(Bool(data=loc))
                if feed_odom:
                    m=Odometry();m.header.stamp=fixture.get_clock().now().to_msg();odom.publish(m)
                at=time.monotonic()+.05
            executor.spin_once(timeout_sec=.02)
    def goal(number,state=2,stamp=None):
        m=GoalStatusArray();s=GoalStatus();s.goal_info.goal_id.uuid=[number]*16
        s.goal_info.stamp=stamp or fixture.get_clock().now().to_msg();s.status=state;m.status_list=[s]
        status.publish(m);return s.goal_info.stamp
    def plan(frame='plan_test_odom',stamp=None,empty=False,points=((0.,0.),(0.,1.),(1.,1.))):
        m=NavPath();m.header.frame_id=frame;m.header.stamp=stamp or fixture.get_clock().now().to_msg()
        if not empty:
            for x,y in points:
                p=PoseStamped();p.header=m.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.w=1.
                m.poses.append(p)
        path.publish(m);return m
    def view():
        c=http.client.HTTPConnection('127.0.0.1',web.server_port,timeout=2)
        c.request('GET','/display/plan.json');r=c.getresponse();data=json.loads(r.read());c.close()
        assert r.status==200;return data
    try:
        spin(1.)
        first=goal(1);spin(.2);old=plan();spin(.7)
        v=view();assert v['available'],v
        assert v['source_topic'] == topic
        import numpy as np
        assert np.allclose(v['points'],[[10,20,0],[9,20,0],[9,21,0]])
        assert v['length_m']==pytest.approx(2.) and v['point_count']==3
        spin(2.4)  # 同一目标执行中，路径不会按点云两秒过期。
        assert view()['available']
        second=goal(2);spin(.6);assert not view()['available']
        path.publish(old);spin(.6);assert not view()['available']
        plan();spin(.6);assert view()['available']
        goal(2,3,second);spin(.4);assert not view()['available']
        goal(2,2,second);plan();spin(.5);assert not view()['available']  # 迟到执行状态不能复活。
        third=goal(3);spin(.2);plan();spin(.6);assert view()['available']
        spin(.6,loc=False);assert not view()['available']
        spin(.6);assert not view()['available']  # 不恢复旧图，等新路径。
        plan('missing_tf');spin(.6);assert not view()['available']
        plan();spin(.6);assert view()['available']
        plan(empty=True);spin(.6);assert not view()['available']
        plan(points=((0.,1.),(1.,1.)));spin(.6);assert view()['available']
        assert np.allclose(view()['points'], [[9,20,0],[9,21,0]])
        spin(1.5,feed_odom=False);assert not view()['available']
        # 只读服务没有任何速度、目标、宇树请求或TF发布者。
        pubs=node.get_publisher_names_and_types_by_node(node.get_name(),node.get_namespace())
        assert {name for name,types in pubs}<={'/rosout','/parameter_events'}
    finally:
        for s in servers:s.shutdown();s.server_close()
        for t in threads:t.join(timeout=2.)
        executor.shutdown();node.destroy_node();fixture.destroy_node();rclpy.shutdown()
