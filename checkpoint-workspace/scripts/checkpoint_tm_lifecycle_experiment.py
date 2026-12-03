"""Controlled lifecycle journal for reactive TM prefix experiments.

This is not a ScenarioRunner serializer. The caller must own every tick and
mutation, and the journal contains explicitly commanded—not inferred—events.
"""
import copy
import json
import math

import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_vad_sensor_experiment as vad_sensors
import multi_vehicle_physics_checkpoint as multi

SCHEMA = 'controlled-tm-lifecycle-prefix-v1'


def validate_journal(journal, map_name='Town02'):
    if not isinstance(journal, dict) or set(journal) != {'actors', 'initial', 'tm_config', 'frames'}:
        raise ValueError('journal requires actors, initial, tm_config and frames')
    actors, initial, frames = journal['actors'], journal['initial'], journal['frames']
    if not isinstance(actors, list) or not 2 <= len(actors) <= 32 or not isinstance(frames, list) or not 1 <= len(frames) <= 2000:
        raise ValueError('invalid actor or frame count')
    if any(not isinstance(actor, dict) for actor in actors):
        raise ValueError('actor specifications must be objects')
    labels = [actor.get('id') for actor in actors]
    manual = [actor.get('id') for actor in actors if actor.get('controller', 'manual') == 'manual']
    traffic = [actor.get('id') for actor in actors if actor.get('controller', 'manual') == 'traffic_manager']
    if (any(not isinstance(label, str) or not label for label in labels) or manual != ['expert'] or
            not traffic or len(labels) != len(set(labels))):
        raise ValueError('one expert and uniquely labeled traffic vehicles are required')
    controls = []
    for frame in frames:
        if not isinstance(frame, dict) or set(frame) != {'events', 'control'} or not isinstance(frame['events'], list):
            raise ValueError('each frame requires ordered events and expert control')
        controls.append({'expert': frame['control']})
    multi.validate_scenario({'map': map_name, 'actors': actors, 'frames': controls + [controls[-1]]}, len(controls))
    reactive.traffic_config({'actors': actors, 'tm_config': journal['tm_config']})
    if (not isinstance(initial, list) or any(not isinstance(label, str) for label in initial) or
            len(initial) != len(set(initial)) or
            any(label not in labels for label in initial) or 'expert' not in initial or
            not set(initial).intersection(traffic)):
        raise ValueError('initial actors must include expert and traffic without duplicates')
    if initial != [label for label in labels if label in set(initial)]:
        raise ValueError('initial actor order must match the catalog spawn order')
    alive = set(initial)
    for frame in frames:
        for event in frame['events']:
            if not isinstance(event, dict) or set(event) != {'action', 'label'}:
                raise ValueError('invalid lifecycle event')
            action, label = event['action'], event['label']
            if not isinstance(label, str) or label not in traffic or action not in ('spawn', 'destroy'):
                raise ValueError('only declared traffic vehicle spawn and destroy events are supported')
            if action == 'spawn':
                if label in alive:
                    raise ValueError('cannot spawn a live actor')
                alive.add(label)
            else:
                if label not in alive:
                    raise ValueError('cannot destroy an absent actor')
                alive.remove(label)
        if not alive.intersection(traffic):
            raise ValueError('at least one traffic vehicle must remain after each event batch')
    return {actor['id']: actor for actor in actors}, alive


def validate_recipe(recipe):
    """Reject malformed or incompatible recipes before a target world is loaded."""
    if not isinstance(recipe, dict) or set(recipe) != {'schema', 'map', 'identity', 'tm_seed',
            'initial_weather', 'fixed_props', 'journal', 'boundary', 'experimental_cameras',
            'experimental_navigation'} or recipe['schema'] != SCHEMA:
        raise ValueError('unsupported lifecycle recipe')
    if recipe['map'] not in ('Town01', 'Town02') or recipe['identity'] != common.fingerprint(recipe['map']):
        raise ValueError('selected map or artifacts differ')
    if type(recipe['tm_seed']) is not int or not 0 <= recipe['tm_seed'] < 2**64:
        raise ValueError('invalid TM seed')
    weather = recipe['initial_weather']
    if (not isinstance(weather, dict) or set(weather) != set(common.WEATHER_FIELDS) or
            any(type(value) not in (int, float) or not math.isfinite(value) for value in weather.values())):
        raise ValueError('invalid initial weather')
    if not isinstance(recipe['fixed_props'], list) or not isinstance(recipe['boundary'], dict):
        raise ValueError('missing fixed props or boundary')
    if json.dumps(recipe['experimental_cameras'], sort_keys=True, allow_nan=False) != \
            json.dumps(vad_sensors.camera_configs(), sort_keys=True, allow_nan=False):
        raise ValueError('unsupported camera configuration')
    vad_sensors.navigation.validate_navigation_config(recipe['experimental_navigation'])
    validate_journal(recipe['journal'], recipe['map'])
    return copy.deepcopy(recipe)


def apply_events(world, actors, tm, tm_port, catalog, tm_config, events, invoke=None):
    """Apply one validated event batch without intentionally advancing time.

    An optional controlled caller may observe each issued operation. This does
    not intercept external mutations or establish server-side hidden state.
    """
    if invoke is None:
        def invoke(operation, label, arguments, action):
            return action()
    frame = world.get_snapshot().frame
    for event in events:
        label = event['label']
        if event['action'] == 'spawn':
            if label in actors:
                raise RuntimeError('cannot spawn live actor {}'.format(label))
            actor = invoke('spawn', label, {'spec': catalog[label]},
                           lambda: multi.spawn_actors(world, [catalog[label]]))[label]
            actors[label] = actor
            invoke('autopilot', label, {'actor_id': actor.id, 'enabled': True, 'tm_port': tm_port},
                   lambda: actor.set_autopilot(True, tm_port))
            config = tm_config[label]
            invoke('auto_lane_change', label, {'actor_id': actor.id, 'enabled': config['auto_lane_change']},
                   lambda: tm.auto_lane_change(actor, config['auto_lane_change']))
            invoke('distance_to_leading_vehicle', label,
                   {'actor_id': actor.id, 'distance': config['distance_to_leading_vehicle']},
                   lambda: tm.distance_to_leading_vehicle(actor, config['distance_to_leading_vehicle']))
            if 'speed_difference' in config:
                invoke('speed_difference', label, {'actor_id': actor.id, 'percentage': config['speed_difference']},
                       lambda: tm.vehicle_percentage_speed_difference(actor, config['speed_difference']))
        elif event['action'] == 'destroy':
            if label not in actors:
                raise RuntimeError('cannot destroy absent actor {}'.format(label))
            actor = actors[label]
            invoke('autopilot', label, {'actor_id': actor.id, 'enabled': False, 'tm_port': tm_port},
                   lambda: actor.set_autopilot(False, tm_port))
            if not invoke('destroy', label, {'actor_id': actor.id}, actor.destroy):
                raise RuntimeError('destroy failed for {}'.format(label))
            del actors[label]
        else:
            raise ValueError('unsupported lifecycle action')
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during lifecycle event batch')


def active_traffic(actors, catalog):
    return sorted(label for label in actors if catalog[label].get('controller', 'manual') == 'traffic_manager')
