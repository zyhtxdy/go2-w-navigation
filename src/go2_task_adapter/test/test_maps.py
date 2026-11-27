import hashlib
import json
import os
from pathlib import Path
import struct
import zlib

import numpy as np
import pytest
if not os.environ.get('DOG_TASK_API_ROOT'):
    pytest.skip('需要公共 dog-task-api 仓库', allow_module_level=True)
from go2_task_adapter.maps import PublishedMap
from go2_task_adapter.public import contract


@pytest.fixture
def map_data(tmp_path):
    source, database = tmp_path / 'source', tmp_path / 'database'
    source.mkdir()
    database.mkdir()
    for name in ('map.pcd', 'manifest.csv'):
        (database / name).write_text('test fixture')
    from go2_offline_navigation.map_io import database_signature
    support = np.array([(x, y, -.5) for x in np.arange(0, 4.01, .2)
                        for y in np.arange(-1, 1.01, .2)])
    obstacles = np.array([[3., 0., 0.]])
    files = {}
    for name, values in (('support.csv', support), ('obstacles.csv', obstacles)):
        np.savetxt(source / name, values, delimiter=',', header='x,y,z', comments='')
        files[name] = dict(sha256=hashlib.sha256((source / name).read_bytes()).hexdigest(), points=len(values))
    (source / 'navigation_map.json').write_text(json.dumps(dict(format_version=1, frame_id='map',
        files=files, database_signature=database_signature(database), terrain_parameters=dict(grid_resolution=.2))))
    return source, database


def test_map_export_hashes_png_orientation_unknown_and_actual_goal_checks(map_data, tmp_path):
    source, database = map_data
    published = PublishedMap(source, database, tmp_path / 'runtime')
    descriptor = published.descriptor
    descriptor.validate()
    assert hashlib.sha256(published.png).hexdigest() == descriptor.image_sha256
    assert json.loads((tmp_path / 'runtime/maps/index.json').read_text())[0]['map_id'] == published.map_id
    assert struct.unpack('>II', published.png[16:24]) == (descriptor.width, descriptor.height)
    pixels = []
    data, offset = published.png, 8
    while offset < len(data):
        size = struct.unpack('>I', data[offset:offset+4])[0]
        kind = data[offset+4:offset+8]
        body = data[offset+8:offset+8+size]
        assert zlib.crc32(kind + body) & 0xffffffff == struct.unpack('>I', data[offset+8+size:offset+12+size])[0]
        if kind == b'IDAT':
            pixels.append(body)
        offset += size + 12
    raw = zlib.decompress(b''.join(pixels))
    assert 205 in raw and 254 in raw and 0 in raw
    for x, y, result in ((1., 0., None), (3., 0., 'TARGET_OCCUPIED'),
                         (1., 1.7, 'TARGET_UNKNOWN'), (100., 0., 'TARGET_OUTSIDE_MAP')):
        assert published.validate_stop(contract.Stop(0, x, y, 0., 'stop', 'forward')) == result
    before = descriptor.content_digest
    second = PublishedMap(source, database, tmp_path / 'other')
    assert before == second.descriptor.content_digest
    metadata = json.loads((source / 'navigation_map.json').read_text())
    metadata['terrain_parameters']['grid_resolution'] = .3
    (source / 'navigation_map.json').write_text(json.dumps(metadata))
    changed = PublishedMap(source, database, tmp_path / 'changed')
    assert before != changed.descriptor.content_digest
    (source / 'support.csv').write_text('changed')
    with pytest.raises(ValueError, match='checksum'):
        PublishedMap(source, database, tmp_path / 'bad')


def test_export_real_lab_map_without_changing_original(tmp_path):
    workspace = Path(__file__).resolve().parents[3]
    source = workspace / 'maps/lab_v1_navigation_guarded_20261026'
    database = workspace / 'maps/lab_v1_database'
    if not source.is_dir():
        pytest.skip('真实地图未随仓库提供')
    before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir() if p.is_file()}
    published = PublishedMap(source, database, tmp_path / 'runtime')
    assert published.descriptor.width > 20 and published.descriptor.height > 20
    after = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir() if p.is_file()}
    assert before == after
