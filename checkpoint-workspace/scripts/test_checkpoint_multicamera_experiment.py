from types import SimpleNamespace
from unittest import mock

import pytest
import checkpoint_multicamera_experiment as multi


def test_only_declared_two_camera_layout_is_accepted():
    configs = multi.camera_configs()
    assert [entry['id'] for entry in multi.validate_camera_configs(configs)] == ['CAM_FRONT', 'CAM_FRONT_LEFT']
    configs[1]['transform']['yaw'] = 0.
    with pytest.raises(ValueError):
        multi.validate_camera_configs(configs)
    configs = multi.camera_configs()
    configs[0]['sensor_tick'] = False
    with pytest.raises(ValueError):
        multi.validate_camera_configs(configs)


def test_guard_rejects_extra_or_missing_sensors():
    snapshot = SimpleNamespace(frame=3, find=lambda actor_id: object())
    visible = [SimpleNamespace(id=1, type_id='vehicle.a'), SimpleNamespace(id=2, type_id='vehicle.b'),
               SimpleNamespace(id=3, type_id='sensor.camera.rgb'), SimpleNamespace(id=4, type_id='sensor.camera.rgb')]
    world = SimpleNamespace(id=7, get_snapshot=lambda: snapshot, get_actors=lambda: visible)
    client = SimpleNamespace(get_world=lambda: world)
    coordinator = multi.MultiCameraCheckpoint(client, world, object(),
        {'expert': SimpleNamespace(id=1), 'traffic': SimpleNamespace(id=2)}, {})
    coordinator.camera_ids = {3, 4}
    with mock.patch.object(multi.live, 'check_settings'), \
         mock.patch.object(multi.fixed_props, 'validate_current'), \
         mock.patch.object(multi.common, 'get_weather', return_value={}):
        assert coordinator._check_world() == (3, {})
        visible.append(SimpleNamespace(id=5, type_id='sensor.camera.rgb'))
        with pytest.raises(RuntimeError, match='visible sensors differ'):
            coordinator._check_world()
        visible.pop()
        visible.pop()
        with pytest.raises(RuntimeError, match='visible sensors differ'):
            coordinator._check_world()
