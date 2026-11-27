from types import SimpleNamespace as S

import numpy as np
import pytest

from go2_task_adapter.plan import PlanView, path_points


def message(points=((0., 0., 0.), (0., 1., 0.), (1., 1., .2)), frame='map'):
    return S(header=S(frame_id=frame, stamp=S(sec=10, nanosec=0)), poses=[
        S(header=S(frame_id=frame, stamp=S(sec=10, nanosec=0)),
          pose=S(position=S(x=x, y=y, z=z))) for x,y,z in points])


def test_path_preserves_all_corners_and_elevation():
    p = path_points(message())
    assert np.array_equal(p, [[0,0,0],[0,1,0],[1,1,.2]])


@pytest.mark.parametrize('bad', ['nan','frame','count','time'])
def test_invalid_path_is_hidden_instead_of_joining_across_bad_points(bad):
    m=message(frame='odom')
    if bad=='nan': m.poses[1].pose.position.x=float('nan')
    if bad=='frame': m.poses[1].header.frame_id='other'
    if bad=='time': m.poses[1].header.stamp.sec=11
    with pytest.raises(ValueError):path_points(m, maximum=2 if bad=='count' else 20000)


def test_cache_follows_execution_health_not_two_second_cloud_expiry():
    now=[10.]
    cache=PlanView(clock=lambda:now[0]);cache.touch()
    cache.put(path_points(message()), 123., 'goal')
    now[0]=40.;cache.touch()
    view=cache.view()
    assert view['available'] and view['age_s']==30.
    assert view['length_m']==2. and view['point_count']==3
    view['points'][0][0]=999
    assert cache.view()['points'][0][0]==0
    now[0]+=2.
    assert not cache.view()['available']
    assert cache.view()['points']==[]


def test_clear_removes_previous_target_geometry():
    cache=PlanView();cache.touch();cache.put(path_points(message()),123.,'old')
    revision=cache.view()['seq']
    cache.clear('新目标');result=cache.view()
    assert not result['available'] and result['seq']>revision and result['points']==[]
