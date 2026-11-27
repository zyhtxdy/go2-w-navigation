"""只读网页展示的几何和数据转换；不改变导航输入或代价。"""
import math
import numpy as np


def rotation(quaternion):
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1.) > .01:
        raise ValueError('变换四元数无效')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def transformed(points, translation, quaternion):
    t = np.asarray(translation, dtype=float)
    p = np.asarray(points)
    if t.shape != (3,) or not np.isfinite(t).all() or not np.isfinite(p).all():
        raise ValueError('变换平移或输入坐标无效')
    return p @ rotation(quaternion).T + t


def cloud_points(message, maximum=8000):
    """解码XYZ，先抽稀再转换；兼容组织点云、行补齐和大小端。"""
    if maximum <= 0:
        raise ValueError('点数上限必须为正')
    fields = {f.name: f for f in message.fields}
    formats, offsets = [], []
    for name in ('x', 'y', 'z'):
        f = fields.get(name)
        if f is None or f.count != 1 or f.datatype not in (7, 8):
            raise ValueError('点云需要浮点XYZ')
        size = 4 if f.datatype == 7 else 8
        if f.offset < 0 or f.offset + size > message.point_step:
            raise ValueError('点云字段越界')
        formats.append(('>' if message.is_bigendian else '<') + ('f4' if size == 4 else 'f8'))
        offsets.append(f.offset)
    if (message.width < 0 or message.height < 0 or message.point_step <= 0 or
            message.row_step < message.width * message.point_step or
            len(message.data) < message.row_step * message.height):
        raise ValueError('点云布局无效')
    dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=formats,
                         offsets=offsets, itemsize=message.point_step))
    count = message.width * message.height
    if count == 0:
        return np.empty((0, 3), dtype=float)
    a = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                   strides=(message.row_step, message.point_step))
    indices = np.arange(0, count, max(1, math.ceil(count / maximum)))
    rows, cols = indices // message.width, indices % message.width
    p = np.column_stack([a[k][rows, cols] for k in ('x', 'y', 'z')])
    return p[np.isfinite(p).all(axis=1)]


def grid_record(message, translation, quaternion, obstacles=False):
    """原始Nav2代价→网页栅格；保持网格，小倾角作yaw俯视近似。"""
    m = message.metadata
    if (m.size_x <= 0 or m.size_y <= 0 or m.size_x * m.size_y > 4000000 or
            len(message.data) != m.size_x * m.size_y or
            not math.isfinite(m.resolution) or m.resolution <= 0):
        raise ValueError('代价地图布局无效或超过400万格')
    p, q = m.origin.position, m.origin.orientation
    r = rotation(quaternion) @ rotation((q.x, q.y, q.z, q.w))
    # 浏览器只支持yaw。地图找平的微小残差允许俯视近似；5度时6m边长
    # 投影误差上限约2.3cm（小于当前5cm格），大倾角不能这样显示。
    if r[2, 2] < math.cos(math.radians(5.)):
        raise ValueError('代价地图非平面倾角超过5度，无法用网页平面栅格准确显示')
    origin = transformed([[p.x, p.y, p.z]], translation, quaternion)[0]
    if not np.isfinite(origin).all():
        raise ValueError('代价地图原点无效')
    values = np.frombuffer(bytes(message.data), dtype=np.uint8)
    if obstacles:
        table = np.zeros(256, dtype=np.uint8)
        table[254], table[255] = 100, 255
    else:
        table = np.array([0] + [1 + (v-1)*97//251 for v in range(1, 253)] +
                         [99, 100, 255], dtype=np.uint8)
    data = table[values].tobytes()
    result = dict(frame='map', stamp=message.header.stamp.sec + message.header.stamp.nanosec*1e-9,
                  resolution=m.resolution, width=m.size_x, height=m.size_y,
                  origin=[float(origin[0]), float(origin[1]), math.atan2(r[1, 0], r[0, 0])], data=data)
    if obstacles:
        result['obstacle_cells'] = data.count(100)
    return result
