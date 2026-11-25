"""Safety checks for the experimental passive-camera coordinator."""
from types import SimpleNamespace
from unittest import mock

import pytest

import checkpoint_rolling_camera_experiment as experiment


def coordinator(visible):
    snapshot = SimpleNamespace(frame=3, find=lambda actor_id: object())
    world = SimpleNamespace(id=7, get_snapshot=lambda: snapshot, get_actors=lambda: visible)
    client = SimpleNamespace(get_world=lambda: world)
    vehicles = {'expert': SimpleNamespace(id=1), 'traffic': SimpleNamespace(id=2)}
    result = experiment.PassiveCameraExperiment(client, world, object(), vehicles, {})
    result.camera_id = 3
    return result


def actors():
    return [SimpleNamespace(id=1, type_id='vehicle.a'),
            SimpleNamespace(id=2, type_id='vehicle.b'),
            SimpleNamespace(id=3, type_id='sensor.camera.rgb')]


def test_camera_guard_only_accepts_the_declared_camera_and_vehicles():
    visible = actors()
    with mock.patch.object(experiment.live, 'check_settings'), \
         mock.patch.object(experiment.fixed_props, 'validate_current'), \
         mock.patch.object(experiment.common, 'get_weather', return_value={'clear': True}):
        assert coordinator(visible)._check_world() == (3, {'clear': True})
        with pytest.raises(RuntimeError, match='one specified RGB sensor'):
            coordinator(visible + [SimpleNamespace(id=4, type_id='sensor.other')])._check_world()
        with pytest.raises(RuntimeError, match='one specified RGB sensor'):
            coordinator(visible[:2])._check_world()
        with pytest.raises(RuntimeError, match='walkers remain unsupported'):
            coordinator(visible + [SimpleNamespace(id=5, type_id='walker.pedestrian')])._check_world()
        with pytest.raises(RuntimeError, match='visible vehicle set differs'):
            coordinator(visible + [SimpleNamespace(id=6, type_id='vehicle.extra')])._check_world()


def test_camera_is_attached_to_requested_ego():
    blueprint = mock.Mock()
    camera = mock.Mock(id=33)
    world = mock.Mock()
    world.get_blueprint_library.return_value.find.return_value = blueprint
    world.spawn_actor.return_value = camera
    parent, transform = object(), object()
    observed, queue = experiment.start_camera(world, transform, parent)
    assert observed is camera
    world.spawn_actor.assert_called_once_with(blueprint, transform, attach_to=parent)
    assert experiment.PassiveCameraExperiment.camera_id == 33
    camera.listen.assert_called_once()
