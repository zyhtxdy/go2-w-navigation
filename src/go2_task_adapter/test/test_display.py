"""展示几何、障碍/膨胀语义和不规则点云布局。"""
from types import SimpleNamespace as S
import math
import struct

import numpy as np
import pytest

from go2_task_adapter.display import cloud_points, grid_record, rotation, transformed


def quaternion(yaw=0.):
    return S(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))


def raw_grid(values=(0, 1, 252, 253, 254, 255), yaw=0.):
    return S(header=S(stamp=S(sec=10, nanosec=0), frame_id='odom'),
             metadata=S(size_x=len(values), size_y=1, resolution=.1,
                        origin=S(position=S(x=2., y=3., z=0.), orientation=quaternion(yaw))),
             data=bytes(values))


def test_costmap_palette_keeps_lethal_inscribed_soft_and_unknown_distinct():
    m = raw_grid()
    assert list(grid_record(m, (0, 0, 0), (0, 0, 0, 1))['data']) == [0, 1, 98, 99, 100, 255]
    obstacle = grid_record(m, (0, 0, 0), (0, 0, 0, 1), obstacles=True)
    assert list(obstacle['data']) == [0, 0, 0, 0, 100, 255]
    assert obstacle['obstacle_cells'] == 1


def test_grid_origin_and_orientation_compose_without_resampling_cells():
    m = raw_grid(yaw=.3)
    a = math.pi/2
    g = grid_record(m, (10, 20, 0), (0, 0, math.sin(a/2), math.cos(a/2)))
    assert np.allclose(g['origin'], (7, 22, a+.3))
    assert g['frame'] == 'map' and g['resolution'] == .1 and g['width'] == 6


@pytest.mark.parametrize('bad', [(0, 0, 0, 0), (0, 0, 0, 2), (0, 0, float('nan'), 1)])
def test_invalid_transform_is_rejected(bad):
    with pytest.raises(ValueError):
        rotation(bad)


def test_tilted_grid_cannot_be_misrepresented_as_flat():
    with pytest.raises(ValueError, match='非平面'):
        grid_record(raw_grid(), (0, 0, 0), (math.sin(.1), 0, 0, math.cos(.1)))


def test_small_map_leveling_residual_uses_bounded_top_view_approximation():
    tilt = math.radians(1.)
    g = grid_record(raw_grid(), (0, 0, 0), (math.sin(tilt/2), 0, 0, math.cos(tilt/2)))
    assert g['origin'][1] == pytest.approx(3*math.cos(tilt))
    assert g['width'] == 6 and g['data'][4] == 100


@pytest.mark.parametrize('mutation', ['length', 'resolution', 'origin'])
def test_malformed_grid_is_rejected(mutation):
    m = raw_grid()
    if mutation == 'length': m.metadata.size_y = 2
    if mutation == 'resolution': m.metadata.resolution = float('nan')
    if mutation == 'origin': m.metadata.origin.position.x = float('inf')
    with pytest.raises(ValueError): grid_record(m, (0, 0, 0), (0, 0, 0, 1))


@pytest.mark.parametrize('bigendian', [False, True])
def test_cloud_decodes_field_offsets_row_padding_and_drops_nonfinite(bigendian):
    prefix = '>' if bigendian else '<'
    record = lambda x,y,z: struct.pack(prefix+'ffff', 42, x, y, z)
    data = record(1,2,3)+record(float('nan'),0,0)+b'\0'*8+record(4,5,6)+record(7,8,9)+b'\0'*8
    m = S(fields=[S(name=k, offset=4+4*i, datatype=7, count=1) for i,k in enumerate('xyz')],
          point_step=16, row_step=40, width=2, height=2, data=data, is_bigendian=bigendian)
    p = cloud_points(m)
    assert np.allclose(p, [[1,2,3],[4,5,6],[7,8,9]])
    assert len(cloud_points(m, maximum=2)) <= 2
    q = (0,0,math.sin(math.pi/4),math.cos(math.pi/4))
    assert np.allclose(transformed(p[:1], (10,20,0), q), [[8,21,3]])
    m.fields[0].offset = 20
    with pytest.raises(ValueError): cloud_points(m)
