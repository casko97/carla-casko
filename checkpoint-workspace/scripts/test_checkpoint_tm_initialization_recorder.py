import copy
from types import SimpleNamespace
import pytest
from checkpoint_tm_initialization_recorder import InitializationRecorder, project_initialization


def recorded_setup():
    world = SimpleNamespace(id=1, frame=10)
    world.get_snapshot = lambda: SimpleNamespace(frame=world.frame)
    world.get_map = lambda: SimpleNamespace(name='/Game/Carla/Maps/Town02')
    rec = InitializationRecorder(world, 8000)
    specs = [{'id': 'expert', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 0},
             {'id': 'traffic', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 1, 'controller': 'traffic_manager'}]
    for spec, actor_id in zip(specs, (10, 11)):
        actor = SimpleNamespace(id=actor_id, type_id=spec['blueprint'], attributes={'role_name': 'test'})
        rec.invoke('spawn', spec['id'], {'spec': spec}, lambda spec=spec, actor=actor: {spec['id']: actor})
    rec.invoke('tm_sync', None, {'tm_port': 8000, 'enabled': True}, lambda: None)
    rec.invoke('tm_seed', None, {'tm_port': 8000, 'seed': 123}, lambda: None)
    rec.invoke('autopilot', 'traffic', {'actor_id': 11, 'enabled': True, 'tm_port': 8000}, lambda: None)
    rec.invoke('auto_lane_change', 'traffic', {'actor_id': 11, 'enabled': False}, lambda: None)
    rec.invoke('distance_to_leading_vehicle', 'traffic', {'actor_id': 11, 'distance': 6.0}, lambda: None)
    return rec.finish(), specs


def test_projects_ordered_initial_setup_and_attributes():
    record, specs = recorded_setup()
    result = project_initialization(record)
    assert result['actors'] == specs and result['initial_ids'] == {'expert': 10, 'traffic': 11}
    assert result['tm_seed'] == 123 and result['tm_port'] == 8000
    assert result['tm_config'] == {'traffic': {'auto_lane_change': False, 'distance_to_leading_vehicle': 6.0}}
    assert result['actor_attributes']['expert'] == {'role_name': 'test'}
    assert record['replayable_journal'] is False


@pytest.mark.parametrize('change', ['missing_seed', 'wrong_id', 'wrong_blueprint', 'failed_call', 'frame_race', 'extra_operation'])
def test_rejects_incomplete_or_inconsistent_initialization(change):
    record, _ = recorded_setup()
    if change == 'missing_seed':
        record['operations'][3]['operation'] = 'missing'
    elif change == 'wrong_id':
        record['operations'][4]['arguments']['actor_id'] = 999
    elif change == 'wrong_blueprint':
        record['operations'][0]['response']['actor_type'] = 'vehicle.other'
    elif change == 'failed_call':
        record['operations'][4]['error'] = {'message': 'failed'}
    elif change == 'frame_race':
        record['operations'][4]['frame_after'] += 1
    else:
        extra = copy.deepcopy(record['operations'][-1])
        extra['sequence'] = len(record['operations'])
        record['operations'].append(extra)
    with pytest.raises(ValueError):
        project_initialization(record)


def test_recorder_marks_partial_failure_and_frame_races():
    world = SimpleNamespace(id=1, frame=10)
    world.get_snapshot = lambda: SimpleNamespace(frame=world.frame)
    world.get_map = lambda: SimpleNamespace(name='Town02')
    rec = InitializationRecorder(world, 8000)
    def advance():
        world.frame += 1
    with pytest.raises(RuntimeError, match='frame changed'):
        rec.invoke('tm_sync', None, {'tm_port': 8000, 'enabled': True}, advance)
    assert rec.failed and rec.operations[0]['frame_after'] == 11
    assert rec.operations[0]['error']['type'] == 'RuntimeError'
    with pytest.raises(RuntimeError, match='closed, failed'):
        rec.finish()


def test_initialization_exception_is_recorded_and_stays_failed():
    world = SimpleNamespace(id=1, get_snapshot=lambda: SimpleNamespace(frame=10),
                            get_map=lambda: SimpleNamespace(name='Town02'))
    rec = InitializationRecorder(world, 8000)
    def fail():
        raise ValueError('rejected')
    with pytest.raises(ValueError, match='rejected'):
        rec.invoke('tm_seed', None, {'tm_port': 8000, 'seed': 1}, fail)
    assert rec.operations[0]['error']['message'] == 'rejected'
    with pytest.raises(RuntimeError):
        rec.finish()
