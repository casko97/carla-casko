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
