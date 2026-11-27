"""Read-only evidence for the experimental reactive checkpoint workflow.

This module does not capture, restore, tick, reload, or mutate the simulator.
The report is conservative and cannot certify a caller's declared history.
"""
from collections import Counter
import math

SCHEMA = 'carla-reactive-checkpoint-preflight-v1'


def _category(type_id):
    if type_id.startswith('vehicle.'):
        return 'vehicle'
    if type_id.startswith('sensor.'):
        return 'sensor'
    if type_id.startswith('walker.pedestrian.'):
        return 'walker'
    if type_id.startswith('controller.ai.'):
        return 'walker_controller'
    if type_id.startswith('static.prop.'):
        return 'prop'
    if type_id.startswith('traffic.traffic_light'):
        return 'traffic_light'
    if type_id.startswith('traffic.') or type_id == 'spectator':
        return 'map_actor'
    return 'other'


def inspect_checkpoint_capability(world):
    """Return bounded read-only evidence about the reactive prefix workflow.

    The caller owns ticking and must prevent concurrent mutations. Identical
    start/end frames do not establish an atomic snapshot or safe restoration.
    This interface deliberately never returns an affirmative compatibility
    verdict: external controller ownership and prefix history are not visible.
    """
    start = world.get_snapshot()
    settings = world.get_settings()
    map_name = world.get_map().name
    actors = []
    read_errors = []
    try:
        visible = list(world.get_actors())
        for actor in visible:
            try:
                type_id, actor_id = actor.type_id, actor.id
                actors.append({'id': actor_id, 'type': type_id,
                               'category': _category(type_id),
                               'role_name': dict(actor.attributes).get('role_name')})
            except RuntimeError as exc:
                read_errors.append('actor metadata unavailable: {}'.format(exc))
    except RuntimeError as exc:
        read_errors.append('actor enumeration failed: {}'.format(exc))
    end = world.get_snapshot()
    actors.sort(key=lambda row: row['id'])
    counts = dict(sorted(Counter(row['category'] for row in actors).items()))
    values = {'synchronous_mode': settings.synchronous_mode,
              'fixed_delta_seconds': settings.fixed_delta_seconds,
              'substepping': settings.substepping,
              'max_substep_delta_time': settings.max_substep_delta_time,
              'max_substeps': settings.max_substeps,
              'deterministic_ragdolls': settings.deterministic_ragdolls}
    reasons = []
    if not settings.synchronous_mode:
        reasons.append('synchronous_mode_required')
    if settings.fixed_delta_seconds is None or not math.isclose(settings.fixed_delta_seconds, .05, abs_tol=1e-7):
        reasons.append('fixed_delta_0_05_required')
    if not settings.substepping or not math.isclose(settings.max_substep_delta_time, .01, abs_tol=1e-7) or settings.max_substeps != 10:
        reasons.append('checkpoint_harness_substeps_required')
    if not settings.deterministic_ragdolls:
        reasons.append('deterministic_ragdolls_required')
    if map_name.rsplit('/', 1)[-1] not in ('Town01', 'Town02'):
        reasons.append('map_outside_reactive_workflow')
    for category, code in [('sensor', 'sensors_outside_reactive_workflow'),
                           ('walker', 'walkers_outside_reactive_workflow'),
                           ('walker_controller', 'walker_controllers_outside_reactive_workflow')]:
        if counts.get(category, 0):
            reasons.append(code)
    if start.frame != end.frame:
        status = 'inconsistent'
    elif read_errors:
        status = 'unknown'
    elif reasons:
        status = 'unsupported'
    else:
        status = 'unknown'
    return {'schema': SCHEMA, 'workflow': 'reactive_traffic_prefix', 'status': status,
            'start_frame': start.frame, 'end_frame': end.frame,
            'same_frame': start.frame == end.frame, 'map': map_name, 'settings': values,
            'actor_counts': counts, 'actors': actors, 'unsupported_reasons': reasons,
            'read_errors': read_errors,
            'unknown_conditions': [
                'traffic_manager_registration_controller_settings_and_random_state',
                'manual_ego_selection_and_tick_mutation_ownership',
                'complete_prefix_and_actor_lifecycle_journal',
                'fixed_props_weather_and_recent_or_active_contacts',
                'scenario_runner_python_state_and_pending_operations',
                'asset_and_running_build_identity',
                'same_frame_snapshot_atomicity_and_unlisted_actor_semantics'],
            'limitations': ['Frame checks cannot detect concurrent mutations within the same frame.',
                            'The actor list may omit actors spawned since the most recent simulation tick.',
                            'The workflow relies on caller-provided setup and prefix history.',
                            'This read-only report is not a checkpoint or restore guarantee.']}
