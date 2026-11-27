from types import SimpleNamespace
from unittest import mock

import carla
import pytest
import checkpoint_tm_prefix_reconstruction
import checkpoint_navigation_experiment as navigation
import checkpoint_tm_same_episode as same_episode
import checkpoint_vad_sensor_experiment as experiment


def scene():
    ego = SimpleNamespace(id=1, type_id='vehicle.audi.tt',
                          get_transform=lambda: carla.Transform())
    traffic = SimpleNamespace(id=2, type_id='vehicle.audi.tt')
    sensors = {}
    for index, (name, spec) in enumerate(experiment.sensor_specs().items(), start=3):
        p = spec['transform']
        transform = carla.Transform(carla.Location(x=p['x'], y=p['y'], z=p['z']),
                                    carla.Rotation(pitch=p['pitch'], yaw=p['yaw'], roll=p['roll']))
        sensors[name] = SimpleNamespace(id=index, type_id=spec['type'], parent=ego,
            attributes={key: str(value) for key, value in spec['attributes'].items()},
            get_transform=lambda transform=transform: transform)
    return ego, traffic, sensors


def test_explicit_suite_contains_six_cameras_overhead_and_navigation():
    ego, _, sensors = scene()
    assert len(sensors) == 9 and 'bev' in sensors and {'GPS', 'IMU'} <= set(sensors)
    experiment.validate_sensor_suite(ego, sensors)
    assert sensors['bev'].attributes['image_size_x'] == '512'


@pytest.mark.parametrize('change', ['missing', 'extra', 'duplicate', 'parent', 'type', 'attribute', 'mount'])
def test_wrong_or_unverified_sensor_suite_is_rejected(change):
    ego, _, sensors = scene()
    if change == 'missing':
        del sensors['GPS']
    elif change == 'extra':
        sensors['collision'] = SimpleNamespace(id=100)
    elif change == 'duplicate':
        sensors['GPS'].id = sensors['IMU'].id
    elif change == 'parent':
        sensors['GPS'].parent = SimpleNamespace(id=100)
    elif change == 'type':
        sensors['IMU'].type_id = 'sensor.other.gnss'
    elif change == 'attribute':
        sensors['IMU'].attributes['noise_seed'] = '99'
    else:
        sensors['bev'].get_transform = lambda: carla.Transform()
    with pytest.raises(ValueError):
        experiment.validate_sensor_suite(ego, sensors)


def test_sensor_allowlist_is_per_instance_and_default_guard_still_rejects():
    ego, traffic, sensors = scene()
    snap = SimpleNamespace(frame=3, find=lambda actor_id: object())
    visible = [ego, traffic] + list(sensors.values())
    world = SimpleNamespace(id=7, get_snapshot=lambda: snap, get_actors=lambda: visible)
    client = SimpleNamespace(get_world=lambda: world)
    actors = {'expert': ego, 'traffic': traffic}
    normal = same_episode.SameEpisodeTrafficCheckpoint(client, world, object(), actors, {})
    selected = experiment.VADSensorCheckpoint(client, world, object(), actors, {}, sensors)
    with mock.patch.object(navigation.live, 'check_settings'), \
         mock.patch.object(navigation.fixed_props, 'validate_current'), \
         mock.patch.object(navigation.common, 'get_weather', return_value={}):
        with pytest.raises(RuntimeError, match='sensors are outside'):
            normal._check_world()
        assert selected._check_world() == (3, {})
        visible.pop()
        with pytest.raises(RuntimeError, match='visible sensors differ'):
            selected._check_world()


def test_prepare_uses_explicit_factory_and_copies_prefix_without_global_patch(monkeypatch):
    ego, traffic, sensors = scene()
    prefix = [{'throttle': .2}]
    original = experiment.reactive.SameEpisodeTrafficCheckpoint
    called = {}
    def prepare(client, world, tm, actors, guard, specs, seed, recorded, weather, config, factory):
        called['factory'] = factory
        return {'prefix': recorded}, object()
    monkeypatch.setattr(experiment.reactive, '_prepare_running_checkpoint', prepare)
    monkeypatch.setattr(experiment.reactive, 'validate_recipe', lambda recipe, **kwargs: recipe)
    recipe, _ = experiment.prepare_running_checkpoint(None, None, None, {'expert': ego, 'traffic': traffic},
                                                       {}, [], 0, prefix, {}, sensors)
    prefix[0]['throttle'] = 1.
    assert recipe['prefix'][0]['throttle'] == .2
    assert len(recipe['experimental_cameras']) == 7
    assert experiment.reactive.SameEpisodeTrafficCheckpoint is original
    assert callable(called['factory'])
