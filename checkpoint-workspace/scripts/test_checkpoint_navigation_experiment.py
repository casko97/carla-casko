from types import SimpleNamespace
from unittest import mock

import pytest
import checkpoint_navigation_experiment as navigation


def test_navigation_config_preserves_seed_and_rejects_unapproved_changes():
    config = navigation.navigation_config()
    assert config['gnss']['attributes']['noise_seed'] == '0'
    assert config['imu']['attributes']['noise_seed'] == '1'
    config['imu']['attributes']['noise_seed'] = '3'
    with pytest.raises(ValueError):
        navigation.validate_navigation_config(config)


def test_speed_uses_signed_vehicle_forward_projection():
    actor = SimpleNamespace(get_velocity=lambda: SimpleNamespace(x=0., y=4., z=0.),
                            get_transform=lambda: SimpleNamespace(rotation=SimpleNamespace(pitch=0., yaw=90.)))
    assert navigation.forward_speed(actor) == pytest.approx(4.)
    actor.get_transform = lambda: SimpleNamespace(rotation=SimpleNamespace(pitch=0., yaw=-90.))
    assert navigation.forward_speed(actor) == pytest.approx(-4.)


def test_guard_rejects_missing_and_extra_navigation_sensors():
    snapshot = SimpleNamespace(frame=3, find=lambda actor_id: object())
    visible = [SimpleNamespace(id=1, type_id='vehicle.a'), SimpleNamespace(id=2, type_id='vehicle.b'),
               SimpleNamespace(id=3, type_id='sensor.camera.rgb'), SimpleNamespace(id=4, type_id='sensor.camera.rgb'),
               SimpleNamespace(id=5, type_id='sensor.other.gnss'), SimpleNamespace(id=6, type_id='sensor.other.imu')]
    world = SimpleNamespace(id=7, get_snapshot=lambda: snapshot, get_actors=lambda: visible)
    client = SimpleNamespace(get_world=lambda: world)
    guard = navigation.NavigationCheckpoint(client, world, object(),
        {'expert': SimpleNamespace(id=1), 'traffic': SimpleNamespace(id=2)}, {})
    guard.sensor_types = {a.id: a.type_id for a in visible if a.type_id.startswith('sensor.')}
    with mock.patch.object(navigation.live, 'check_settings'), \
         mock.patch.object(navigation.fixed_props, 'validate_current'), \
         mock.patch.object(navigation.common, 'get_weather', return_value={}):
        assert guard._check_world() == (3, {})
        visible.pop()
        with pytest.raises(RuntimeError, match='visible sensors differ'):
            guard._check_world()
