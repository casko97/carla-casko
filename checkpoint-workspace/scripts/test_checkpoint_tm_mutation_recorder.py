import copy
from types import SimpleNamespace
import pytest
from checkpoint_tm_mutation_recorder import MutationRecorder, derive_controlled_journal


def make_capture():
    world = SimpleNamespace(frame=42)
    world.get_snapshot = lambda: SimpleNamespace(frame=world.frame)
    r = MutationRecorder(world)
    actors = [{'id': 'expert', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 0},
              {'id': 'traffic', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 1, 'controller': 'traffic_manager'},
              {'id': 'later', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 2, 'controller': 'traffic_manager'}]
    config = {'traffic': {'auto_lane_change': False, 'distance_to_leading_vehicle': 6.0},
              'later': {'auto_lane_change': False, 'distance_to_leading_vehicle': 6.0}}
    r.begin_tick({'brake': 1.0})
    new = SimpleNamespace(id=12, type_id='vehicle.audi.tt')
    r.invoke('spawn', 'later', {'spec': actors[2]}, lambda: {'later': new})
    r.invoke('autopilot', 'later', {'actor_id': 12, 'enabled': True, 'tm_port': 8000}, lambda: None)
    r.invoke('auto_lane_change', 'later', {'actor_id': 12, 'enabled': False}, lambda: None)
    r.invoke('distance_to_leading_vehicle', 'later', {'actor_id': 12, 'distance': 6.0}, lambda: None)
    world.frame += 1
    r.end_tick()
    r.begin_tick({'brake': 1.0})
    r.invoke('autopilot', 'traffic', {'actor_id': 11, 'enabled': False, 'tm_port': 8000}, lambda: None)
    r.invoke('destroy', 'traffic', {'actor_id': 11}, lambda: True)
    world.frame += 1
    r.end_tick()
    return r.export(), actors, config


def project(data, actors, config):
    return derive_controlled_journal(data, actors, ['expert', 'traffic'], {'expert': 10, 'traffic': 11}, config, 8000)


def test_captured_calls_project_to_ordered_controlled_events():
    data, actors, config = make_capture()
    journal = project(data, actors, config)
    assert journal['frames'] == [{'events': [{'action': 'spawn', 'label': 'later'}], 'control': {'brake': 1.0}},
                                 {'events': [{'action': 'destroy', 'label': 'traffic'}], 'control': {'brake': 1.0}}]
    assert data['replayable_journal'] is False
    assert data['operations'][1]['response'] == {'returned_none': True}


@pytest.mark.parametrize('change', ['missing_call', 'wrong_actor', 'false_destroy', 'tick_gap', 'unexpected_call'])
def test_projection_rejects_incomplete_or_inconsistent_capture(change):
    data, actors, config = make_capture()
    if change == 'missing_call':
        data['operations'][2]['operation'] = 'missing'
    elif change == 'wrong_actor':
        data['operations'][1]['arguments']['actor_id'] = 999
    elif change == 'false_destroy':
        data['operations'][-1]['response']['returned_bool'] = False
    elif change == 'tick_gap':
        data['ticks'][1]['frame_before'] += 1
    else:
        data['operations'][-1]['operation'] = 'unexpected'
    with pytest.raises(ValueError):
        project(data, actors, config)


def test_recorder_invalidates_unexpected_tick_and_records_failure():
    world = SimpleNamespace(frame=42)
    world.get_snapshot = lambda: SimpleNamespace(frame=world.frame)
    r = MutationRecorder(world)
    r.begin_tick({'brake': 1.0})
    def advance():
        world.frame += 1
    with pytest.raises(RuntimeError, match='advanced during'):
        r.invoke('autopilot', 'traffic', {}, advance)
    assert r.operations[0]['frame_before'] == 42 and r.operations[0]['frame_after'] == 43
    with pytest.raises(RuntimeError, match='invalid'):
        r.export()


def test_exception_is_recorded_and_prohibits_export():
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=1))
    r = MutationRecorder(world)
    r.begin_tick({'brake': 1.0})
    def fail():
        raise ValueError('simulator rejected operation')
    with pytest.raises(ValueError):
        r.invoke('destroy', 'traffic', {'actor_id': 1}, fail)
    assert r.operations[0]['error']['message'] == 'simulator rejected operation'
    with pytest.raises(RuntimeError, match='invalid'):
        r.export()


def test_false_destroy_and_snapshot_failure_invalidate_recorder():
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=1))
    r = MutationRecorder(world)
    r.begin_tick({'brake': 1.0})
    assert r.invoke('destroy', 'traffic', {'actor_id': 1}, lambda: False) is False
    assert r.operations[0]['response'] == {'returned_bool': False}
    with pytest.raises(RuntimeError, match='invalid'):
        r.export()

    def no_snapshot():
        raise RuntimeError('snapshot unavailable')
    r = MutationRecorder(SimpleNamespace(get_snapshot=no_snapshot))
    with pytest.raises(RuntimeError, match='snapshot unavailable'):
        r.begin_tick({'brake': 1.0})
    with pytest.raises(RuntimeError, match='invalid'):
        r.export()


def test_control_batch_records_response_and_observed_control(monkeypatch):
    import checkpoint_tm_mutation_recorder as module
    world = SimpleNamespace(frame=42)
    world.get_snapshot = lambda: SimpleNamespace(frame=world.frame)
    def tick():
        world.frame += 1
        return world.frame
    world.tick = tick
    actor = SimpleNamespace(id=10, get_control=lambda: SimpleNamespace(throttle=0., steer=0., brake=1.,
        hand_brake=False, reverse=False, manual_gear_shift=False, gear=1))
    seen = []
    client = SimpleNamespace(apply_batch_sync=lambda commands, tick: seen.append((commands, tick)) or [SimpleNamespace(error='')])
    monkeypatch.setattr(module, '_make_control_command', lambda actor_id, control: (actor_id, control))
    r = MutationRecorder(world)
    r.begin_tick({'brake': 1.0})
    r.apply_control_and_tick(client, actor)
    result = r.export()
    assert result['schema'] == 'controlled-tm-mutation-observations-v2'
    control = result['ticks'][0]['control_batch']
    assert seen == [([(10, {'brake': 1.0})], False)]
    assert control['response_errors'] == [''] and control['frame_after_response'] == 42
    assert control['tick_return'] == control['frame_after_tick'] == 43
    assert control['observed_control']['brake'] == 1.


@pytest.mark.parametrize('mode', ['batch_error', 'response_frame_race', 'wrong_response_count'])
def test_control_batch_failure_prevents_tick_and_invalidates_recording(monkeypatch, mode):
    import checkpoint_tm_mutation_recorder as module
    world = SimpleNamespace(frame=42, tick_calls=0)
    world.get_snapshot = lambda: SimpleNamespace(frame=world.frame)
    def tick():
        world.tick_calls += 1
        world.frame += 1
        return world.frame
    world.tick = tick
    actor = SimpleNamespace(id=10)
    def apply(commands, tick):
        if mode == 'response_frame_race':
            world.frame += 1
        if mode == 'wrong_response_count':
            return []
        return [SimpleNamespace(error='failure' if mode == 'batch_error' else '')]
    monkeypatch.setattr(module, '_make_control_command', lambda actor_id, control: None)
    r = MutationRecorder(world)
    r.begin_tick({'brake': 1.0})
    with pytest.raises(RuntimeError):
        r.apply_control_and_tick(SimpleNamespace(apply_batch_sync=apply), actor)
    assert world.tick_calls == 0
    assert 'error' in r.pending['control_batch']
    with pytest.raises(RuntimeError, match='invalid'):
        r.export()


@pytest.mark.parametrize('change', ['missing', 'actor', 'response', 'frame', 'control', 'observed'])
def test_projection_requires_consistent_v2_batch_evidence(change):
    data, actors, config = make_capture()
    data['schema'] = 'controlled-tm-mutation-observations-v2'
    for tick in data['ticks']:
        tick['control_batch'] = {'actor_id': 10, 'requested_control': tick['requested_control'],
            'frame_before': tick['frame_before'], 'frame_after_response': tick['frame_before'],
            'response_errors': [''], 'tick_return': tick['frame_after'],
            'frame_after_tick': tick['frame_after'], 'observed_control': {'throttle': 0., 'steer': 0., 'brake': 1.,
                'hand_brake': False, 'reverse': False, 'manual_gear_shift': False, 'gear': 1}}
    assert project(data, actors, config)['frames']
    batch = data['ticks'][0]['control_batch']
    if change == 'missing':
        del data['ticks'][0]['control_batch']
    elif change == 'actor':
        batch['actor_id'] = 999
    elif change == 'response':
        batch['response_errors'] = ['error']
    elif change == 'frame':
        batch['frame_after_response'] += 1
    elif change == 'control':
        batch['requested_control'] = {'throttle': 1.0}
    else:
        batch['observed_control']['brake'] = .5
    with pytest.raises(ValueError, match='control batch'):
        project(data, actors, config)
