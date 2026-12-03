import copy
from types import SimpleNamespace

import pytest
import checkpoint_tm_lifecycle_experiment as lifecycle


def journal():
    actors = [{'id': 'expert', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 0},
              {'id': 'traffic', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 1,
               'controller': 'traffic_manager'},
              {'id': 'later', 'blueprint': 'vehicle.audi.tt', 'spawn_index': 2,
               'controller': 'traffic_manager'}]
    config = {'auto_lane_change': False, 'distance_to_leading_vehicle': 6.0}
    return {'actors': actors, 'initial': ['expert', 'traffic'],
            'tm_config': {'traffic': copy.deepcopy(config), 'later': copy.deepcopy(config)},
            'frames': [{'events': [{'action': 'spawn', 'label': 'later'}], 'control': {'brake': 1.0}},
                       {'events': [{'action': 'destroy', 'label': 'traffic'}], 'control': {'brake': 1.0}}]}


def test_valid_journal_reconstructs_alive_set():
    catalog, alive = lifecycle.validate_journal(journal())
    assert set(catalog) == {'expert', 'traffic', 'later'}
    assert alive == {'expert', 'later'}


def test_recipe_is_copied_and_rejects_identity_or_sensor_changes(monkeypatch):
    monkeypatch.setattr(lifecycle.common, 'fingerprint', lambda name: {'id': 'test'})
    recipe = {'schema': lifecycle.SCHEMA, 'map': 'Town02', 'identity': {'id': 'test'}, 'tm_seed': 0,
              'initial_weather': {name: 0.0 for name in lifecycle.common.WEATHER_FIELDS},
              'fixed_props': [], 'journal': journal(), 'boundary': {},
              'experimental_cameras': lifecycle.vad_sensors.camera_configs(),
              'experimental_navigation': lifecycle.vad_sensors.navigation.navigation_config()}
    result = lifecycle.validate_recipe(recipe)
    recipe['journal']['frames'][0]['control']['brake'] = .5
    assert result['journal']['frames'][0]['control']['brake'] == 1.0
    changed = copy.deepcopy(result)
    changed['identity']['id'] = 'other'
    with pytest.raises(ValueError, match='artifacts differ'):
        lifecycle.validate_recipe(changed)
    changed = copy.deepcopy(result)
    changed['experimental_cameras'][0]['fov'] = 71
    with pytest.raises(ValueError, match='camera configuration'):
        lifecycle.validate_recipe(changed)


@pytest.mark.parametrize('change', ['duplicate', 'absent_destroy', 'expert_destroy', 'unknown',
                                    'empty_traffic', 'invalid_control', 'missing_config', 'initial_order'])
def test_journal_rejects_unreplayable_actor_transitions(change):
    data = journal()
    if change == 'duplicate':
        data['frames'][0]['events'][0]['label'] = 'traffic'
    elif change == 'absent_destroy':
        data['frames'][0]['events'][0]['action'] = 'destroy'
    elif change == 'expert_destroy':
        data['frames'][1]['events'][0]['label'] = 'expert'
    elif change == 'unknown':
        data['frames'][0]['events'][0]['label'] = 'missing'
    elif change == 'empty_traffic':
        data['frames'][0]['events'] = [{'action': 'destroy', 'label': 'traffic'}]
    elif change == 'invalid_control':
        data['frames'][1]['control'] = {'throttle': 2.0}
    elif change == 'missing_config':
        del data['tm_config']['later']
    else:
        data['initial'] = ['traffic', 'expert']
    with pytest.raises(ValueError):
        lifecycle.validate_journal(data)


def test_event_batch_registers_then_destroys_without_ticking(monkeypatch):
    data = journal()
    catalog, _ = lifecycle.validate_journal(data)
    calls = []
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=42))
    actor = SimpleNamespace(id=9, set_autopilot=lambda enabled, port: calls.append(('autopilot', enabled, port)),
                            destroy=lambda: calls.append(('destroy',)) or True)
    monkeypatch.setattr(lifecycle.multi, 'spawn_actors', lambda world, specs: {'later': actor})
    tm = SimpleNamespace(auto_lane_change=lambda a, v: calls.append(('lane', v)),
                         distance_to_leading_vehicle=lambda a, v: calls.append(('distance', v)))
    actors = {'expert': object(), 'traffic': actor}
    lifecycle.apply_events(world, actors, tm, 8000, catalog, data['tm_config'], data['frames'][0]['events'])
    assert actors['later'] is actor and calls[:3] == [('autopilot', True, 8000), ('lane', False), ('distance', 6.0)]
    lifecycle.apply_events(world, actors, tm, 8000, catalog, data['tm_config'], data['frames'][1]['events'])
    assert 'traffic' not in actors and calls[-2:] == [('autopilot', False, 8000), ('destroy',)]


def test_event_batch_detects_an_unexpected_tick(monkeypatch):
    data = journal()
    catalog, _ = lifecycle.validate_journal(data)
    frames = iter([42, 43])
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=next(frames)))
    actor = SimpleNamespace(id=9, set_autopilot=lambda *args: None)
    monkeypatch.setattr(lifecycle.multi, 'spawn_actors', lambda world, specs: {'later': actor})
    tm = SimpleNamespace(auto_lane_change=lambda *args: None, distance_to_leading_vehicle=lambda *args: None)
    with pytest.raises(RuntimeError, match='world advanced'):
        lifecycle.apply_events(world, {'expert': object()}, tm, 8000, catalog, data['tm_config'],
                               data['frames'][0]['events'])
