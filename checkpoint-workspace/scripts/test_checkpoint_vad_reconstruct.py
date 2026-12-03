import copy
from types import SimpleNamespace

import pytest
import checkpoint_vad_sensor_experiment as experiment


def recipe():
    return {'map': 'Town02', 'identity': {'id': 'test'}, 'tm_seed': 0, 'actors': [], 'initial_weather': {},
            'fixed_props': [], 'prefix': [{'brake': 1.0}, {'throttle': .2}],
            'boundary': {'expected': 1}, 'experimental_cameras': experiment.camera_configs(),
            'experimental_navigation': experiment.navigation.navigation_config()}


@pytest.mark.parametrize('change', ['camera', 'navigation', 'mixed', 'missing'])
def test_rejects_unsupported_sensor_recipes_before_world_reload(monkeypatch, change):
    monkeypatch.setattr(experiment.reactive, 'validate_recipe', lambda value, **kwargs: value)
    changed = recipe()
    if change == 'camera':
        changed['experimental_cameras'][0]['fov'] = 71
    elif change == 'navigation':
        changed['experimental_navigation']['imu']['attributes']['noise_seed'] = '3'
    elif change == 'mixed':
        changed['experimental_camera'] = {}
    else:
        del changed['experimental_cameras']
    called = []
    monkeypatch.setattr(experiment.reactive, 'setup', lambda *args: called.append('setup'))
    with pytest.raises(ValueError):
        experiment.reconstruct(None, changed, 1, start_sensors=lambda *args: None,
                               replay_tick=lambda *args: None, close_sensors=lambda *args: None)
    assert not called


def setup_fakes(monkeypatch):
    monkeypatch.setattr(experiment.reactive, 'validate_recipe', lambda value, **kwargs: value)
    snapshot = SimpleNamespace(frame=10)
    world = SimpleNamespace(id=5, get_snapshot=lambda: snapshot)
    actors = {'expert': object(), 'traffic': object()}
    tm, sensors, context = object(), {'front': object()}, object()
    closed = []
    monkeypatch.setattr(experiment.reactive, 'setup',
        lambda *args: (world, {'records': []}, [], actors, tm))
    monkeypatch.setattr(experiment.fixed_props, 'canonical', lambda records: [])
    monkeypatch.setattr(experiment.reactive, 'traffic_labels', lambda specs: ['traffic'])
    monkeypatch.setattr(experiment.reactive, 'boundary', lambda *args: {'expected': 1})
    monkeypatch.setattr(experiment.common, 'fingerprint', lambda name: {'id': 'test'})
    monkeypatch.setattr(experiment.reactive, 'close', lambda *args: closed.append('vehicles'))
    class Slot:
        def __init__(self, *args):
            pass
        def capture(self):
            return snapshot.frame
    monkeypatch.setattr(experiment, 'VADSensorCheckpoint', Slot)
    def start(world, ego):
        return sensors, context
    def tick(client, world, actors, action, ctx):
        assert ctx is context
        snapshot.frame += 1
    def close(value):
        assert value is sensors
        closed.append('sensors')
    return world, snapshot, actors, tm, sensors, context, closed, start, tick, close


def test_rebuilds_prefix_and_returns_caller_owned_session(monkeypatch):
    world, snapshot, actors, tm, sensors, context, closed, start, tick, close = setup_fakes(monkeypatch)
    result = experiment.reconstruct(object(), recipe(), 8600,
                                    start_sensors=start, replay_tick=tick, close_sensors=close)
    assert snapshot.frame == 12
    assert result[:5] == (world, actors, tm, sensors, context)
    assert not closed


def test_reconstruction_freezes_recipe_before_callbacks_run(monkeypatch):
    _, snapshot, _, _, _, _, _, start, tick, close = setup_fakes(monkeypatch)
    data = recipe()
    observed = []
    def mutating_tick(client, world, actors, action, context):
        observed.append(dict(action))
        data['prefix'][1]['throttle'] = .9
        data['boundary']['expected'] = 99
        tick(client, world, actors, action, context)
    experiment.reconstruct(object(), data, 8600, start_sensors=start,
                           replay_tick=mutating_tick, close_sensors=close)
    assert snapshot.frame == 12
    assert observed == [{'brake': 1.0}, {'throttle': .2}]


def test_missing_tick_or_boundary_mismatch_cleans_up(monkeypatch):
    _, snapshot, _, _, _, _, closed, start, _, close = setup_fakes(monkeypatch)
    with pytest.raises(RuntimeError, match='exactly one frame'):
        experiment.reconstruct(object(), recipe(), 8600, start_sensors=start,
                               replay_tick=lambda *args: None, close_sensors=close)
    assert closed == ['sensors', 'vehicles']


def test_boundary_mismatch_does_not_return_session(monkeypatch):
    _, _, _, _, _, _, closed, start, tick, close = setup_fakes(monkeypatch)
    changed = copy.deepcopy(recipe())
    changed['boundary']['expected'] = 2
    with pytest.raises(RuntimeError, match='boundary differs'):
        experiment.reconstruct(object(), changed, 8600, start_sensors=start,
                               replay_tick=tick, close_sensors=close)
    assert closed == ['sensors', 'vehicles']


def test_changed_artifacts_prevent_acceptance_and_clean_up(monkeypatch):
    _, _, _, _, _, _, closed, start, tick, close = setup_fakes(monkeypatch)
    monkeypatch.setattr(experiment.common, 'fingerprint', lambda name: {'id': 'changed'})
    with pytest.raises(RuntimeError, match='artifacts changed'):
        experiment.reconstruct(object(), recipe(), 8600, start_sensors=start,
                               replay_tick=tick, close_sensors=close)
    assert closed == ['sensors', 'vehicles']
