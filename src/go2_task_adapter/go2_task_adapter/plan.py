"""实际全局路径的只读展示缓存；不生成、平滑或修改规划路径。"""
import copy
import math
import threading
import time

import numpy as np


def path_points(message, maximum=20000):
    if not message.header.frame_id:
        raise ValueError('路径坐标系为空')
    if len(message.poses) > maximum:
        raise ValueError('路径超过20000点，未做截断或拉直')
    points = []
    for pose in message.poses:
        if pose.header.frame_id and pose.header.frame_id != message.header.frame_id:
            raise ValueError('路径含不同坐标系的点')
        if message.header.frame_id != 'map':
            stamp = pose.header.stamp
            if ((stamp.sec or stamp.nanosec) and
                    (stamp.sec != message.header.stamp.sec or stamp.nanosec != message.header.stamp.nanosec)):
                raise ValueError('非map路径的点时间戳不一致')
        p = pose.pose.position
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            raise ValueError('路径含无效坐标')
        points.append((p.x, p.y, p.z))
    return np.asarray(points, dtype=float).reshape((-1, 3))


class PlanView:
    def __init__(self, clock=time.monotonic, source_topic='/plan'):
        self.clock, self.lock = clock, threading.Lock()
        self.seq, self.value, self.updated, self.heartbeat = 0, None, 0., -math.inf
        self.source_topic = source_topic
        self.reason = '等待 ' + source_topic + ' 路径'

    def clear(self, reason):
        with self.lock:
            if self.value is not None or reason != self.reason:
                self.seq += 1
            self.value, self.reason = None, reason

    def touch(self):
        with self.lock:
            self.heartbeat = self.clock()

    def put(self, points, stamp, goal_id):
        with self.lock:
            self.value = dict(frame='map', source_topic=self.source_topic, stamp=stamp,
                              goal_id=goal_id, points=points.tolist(), point_count=len(points),
                              length_m=float(np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1).sum()))
            self.updated, self.reason = self.clock(), ''
            self.seq += 1

    def view(self):
        with self.lock:
            if self.value is not None and self.clock()-self.heartbeat > 1.5:
                self.value, self.reason = None, '展示状态断流，隐藏旧路径'
                self.seq += 1
            return dict(available=self.value is not None, reason=self.reason, seq=self.seq,
                        age_s=max(0., self.clock()-self.updated) if self.value is not None else None,
                        **(copy.deepcopy(self.value) if self.value is not None else dict(points=[])))
