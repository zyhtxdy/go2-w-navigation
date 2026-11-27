"""从经过校验的本组离线地形图生成网页底图；不改原地图。"""
import hashlib
import json
import math
from pathlib import Path
import struct
import uuid
import zlib

import numpy as np
from go2_offline_navigation.map_io import load_map, map_identity
from go2_task_adapter.public import contract


def atomic_write(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        temporary.write_bytes(data)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def png_image(pixels):
    """8 位灰度 PNG；数组第零行对应图片顶部。"""
    height, width = pixels.shape
    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data +
                struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff))
    rows = b''.join(b'\0' + row.tobytes() for row in pixels)
    return (b'\x89PNG\r\n\x1a\n' +
            chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))


class PublishedMap:
    def __init__(self, directory, database, data_dir, name='go2_lab', resolution=.10):
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('底图分辨率必须为正数')
        self.metadata, self.support, self.obstacles = load_map(directory, database)
        self.native = map_identity(self.metadata, self.support, self.obstacles)
        self.directory = str(Path(directory).expanduser().resolve())
        self.database = str(Path(database).expanduser().resolve())
        self.resolution = resolution
        self.spacing = float(self.metadata.get('terrain_parameters', {}).get('grid_resolution', .2))
        self.support_radius = max(.15, self.spacing * .8)
        all_points = np.concatenate((self.support[:, :2], self.obstacles[:, :2]))
        self.origin = np.floor((all_points.min(axis=0) - 1.) / resolution) * resolution
        width, height = np.ceil((all_points.max(axis=0) + 1. - self.origin) / resolution).astype(int)
        if width * height > 16000000:
            raise ValueError('网页底图超过 1600 万像素，请增大底图分辨率')
        raster = np.full((height, width), 205, dtype=np.uint8)
        # 白色是有限邻域内实际扫描到的支撑面；灰色保持未知，不填满整个包围盒。
        support_cells = np.floor((self.support[:, :2] - self.origin) / resolution).astype(int)
        radius = int(math.ceil(self.support_radius / resolution))
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                if math.hypot(dx, dy) * resolution > self.support_radius:
                    continue
                cells = support_cells + [dx, dy]
                valid = ((cells[:, 0] >= 0) & (cells[:, 0] < width) &
                         (cells[:, 1] >= 0) & (cells[:, 1] < height))
                cells = cells[valid]
                raster[height - 1 - cells[:, 1], cells[:, 0]] = 254
        cells = np.floor((self.obstacles[:, :2] - self.origin) / resolution).astype(int)
        if len(cells):
            raster[height - 1 - cells[:, 1], cells[:, 0]] = 0
        self.png = png_image(raster)
        definition = dict(native=self.native, resolution=resolution, name=name,
                          origin=self.origin.tolist(), width=int(width), height=int(height),
                          image_sha256=hashlib.sha256(self.png).hexdigest(),
                          metadata={k: v for k, v in self.metadata.items() if not k.startswith('_')})
        digest = hashlib.sha256(json.dumps(definition, sort_keys=True).encode()).hexdigest()
        self.descriptor = contract.MapDescriptor(
            map_id=name + '@' + digest[:12], name=name, resolution=resolution,
            origin=[*self.origin.tolist(), 0.], width=int(width), height=int(height),
            has_raster=True, image_sha256=hashlib.sha256(self.png).hexdigest(), content_digest=digest)
        self.descriptor.validate()
        maps = Path(data_dir) / 'maps'
        atomic_write(maps / (self.descriptor.map_id + '.png'), self.png)
        atomic_write(maps / 'index.json', json.dumps(
            [contract.to_dict(self.descriptor)], ensure_ascii=False).encode())

    @property
    def map_id(self):
        return self.descriptor.map_id

    def validate_stop(self, stop):
        """目标内容预检；整条路线仍由原来的地形规划器和碰撞检测决定。"""
        d = self.descriptor
        if not (d.origin[0] <= stop.x < d.origin[0] + d.width * d.resolution and
                d.origin[1] <= stop.y < d.origin[1] + d.height * d.resolution):
            return 'TARGET_OUTSIDE_MAP'
        distance = np.sum((self.support[:, :2] - [stop.x, stop.y]) ** 2, axis=1)
        if distance.min() > self.support_radius ** 2:
            return 'TARGET_UNKNOWN'
        if len(self.obstacles):
            yaw = math.radians(stop.yaw_deg)
            delta = self.obstacles[:, :2] - [stop.x, stop.y]
            x = delta[:, 0] * math.cos(yaw) + delta[:, 1] * math.sin(yaw)
            y = -delta[:, 0] * math.sin(yaw) + delta[:, 1] * math.cos(yaw)
            # 与本组当前 Go2W 矩形轮廓一致；这是静态目标预检，不代替 Nav2 检查。
            if np.any((np.abs(x) <= .41) & (np.abs(y) <= .26)):
                return 'TARGET_OCCUPIED'
        return None
