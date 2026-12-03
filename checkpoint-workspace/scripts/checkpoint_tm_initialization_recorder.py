"""Controlled initial vehicle and TM setup observations; not benchmark interception."""
import copy
import json
import threading


class InitializationRecorder:
    def __init__(self, world, tm_port):
        self.world = world
        self.owner = threading.get_ident()
        self.episode = world.id
        self.frame = world.get_snapshot().frame
        self.map_name = world.get_map().name.rsplit('/', 1)[-1]
        self.tm_port = tm_port
        self.operations = []
        self.failed = False
        self.finished = False

    def _check(self):
        if self.failed or self.finished or threading.get_ident() != self.owner:
            self.failed = True
            raise RuntimeError('initialization recorder is closed, failed or not owned by this thread')
        try:
            frame = self.world.get_snapshot().frame
        except Exception:
            self.failed = True
            raise
        if self.world.id != self.episode or frame != self.frame:
            self.failed = True
            raise RuntimeError('world episode or frame changed during recorded initialization')

    def invoke(self, operation, label, arguments, action):
        self._check()
        arguments = json.loads(json.dumps(arguments, allow_nan=False))
        row = {'sequence': len(self.operations), 'frame_before': self.frame, 'operation': operation,
               'label': label, 'arguments': arguments}
        try:
            result = action()
            if operation == 'spawn':
                actor = result[label]
                row['response'] = {'actor_id': actor.id, 'actor_type': actor.type_id,
                                   'attributes': dict(actor.attributes)}
            elif result is None:
                row['response'] = {'returned_none': True}
            else:
                raise TypeError('unsupported initialization result')
            self._check()
            row['frame_after'] = self.frame
        except Exception as exc:
            self.failed = True
            row['error'] = {'type': type(exc).__name__, 'message': str(exc)}
            try:
                row['frame_after'] = self.world.get_snapshot().frame
            except Exception as snapshot_error:
                row['frame_after_error'] = str(snapshot_error)
            self.operations.append(row)
            raise
        self.operations.append(row)
        return result

    def finish(self):
        self._check()
        self.finished = True
        return copy.deepcopy({'schema': 'controlled-tm-initialization-observations-v1',
            'episode': self.episode, 'frame': self.frame, 'map': self.map_name, 'tm_port': self.tm_port,
            'operations': self.operations, 'replayable_journal': False,
            'limitations': ['only explicitly routed initialization calls are recorded',
                'world loading, fixed-prop preparation, other clients and scenario setup are outside this recording',
                'None responses do not prove TM internal state or server-side completion',
                'same frame does not prove atomicity; failed calls may leave partial mutations',
                'sensors, contacts and ScenarioRunner state are not captured']})


def project_initialization(observation):
    """Validate and project the strictly ordered controlled setup operations.

    Caller ownership and complete routing cannot be proven from these records.
    Map loading, fixed props and weather are supplied separately to replay.
    """
    import checkpoint_tm_prefix_reconstruction as reactive
    import multi_vehicle_physics_checkpoint as multi
    if (not isinstance(observation, dict) or observation.get('schema') != 'controlled-tm-initialization-observations-v1'
            or observation.get('replayable_journal') is not False or observation.get('map') not in ('Town01', 'Town02')
            or type(observation.get('tm_port')) is not int or not 1 <= observation['tm_port'] <= 65535
            or type(observation.get('frame')) is not int or observation['frame'] < 0):
        raise ValueError('unsupported initialization observation')
    rows = observation.get('operations')
    if not isinstance(rows, list) or not rows:
        raise ValueError('missing initialization operations')
    frame, port = observation['frame'], observation['tm_port']
    for i, row in enumerate(rows):
        if (not isinstance(row, dict) or row.get('sequence') != i or row.get('frame_before') != frame or
                row.get('frame_after') != frame or 'error' in row):
            raise ValueError('invalid initialization ordering or frame')
    actors, initial_ids, attributes, index = [], {}, {}, 0
    while index < len(rows) and rows[index].get('operation') == 'spawn':
        row = rows[index]
        spec = row.get('arguments', {}).get('spec')
        response = row.get('response')
        if (not isinstance(spec, dict) or not isinstance(response, dict) or
                set(response) != {'actor_id', 'actor_type', 'attributes'} or
                not isinstance(spec.get('id'), str) or not spec['id'] or row.get('label') != spec['id'] or
                row['arguments'] != {'spec': spec} or spec['id'] in initial_ids or
                type(response.get('actor_id')) is not int or response['actor_id'] <= 0 or response['actor_id'] in initial_ids.values() or
                response.get('actor_type') != spec.get('blueprint') or not isinstance(response.get('attributes'), dict) or
                any(not isinstance(key, str) or not isinstance(value, str) for key, value in response['attributes'].items())):
            raise ValueError('invalid initial actor spawn observation')
        initial_ids[spec['id']] = response['actor_id']
        attributes[spec['id']] = response['attributes']
        actors.append(spec)
        index += 1
    traffic = [a['id'] for a in actors if a.get('controller', 'manual') == 'traffic_manager']
    if [a['id'] for a in actors if a.get('controller', 'manual') == 'manual'] != ['expert'] or not traffic:
        raise ValueError('controlled setup needs one expert and traffic')
    def take(name, label, args):
        nonlocal index
        if index >= len(rows):
            raise ValueError('incomplete initialization operations')
        row = rows[index]
        if (row.get('operation') != name or row.get('label') != label or row.get('arguments') != args or
                row.get('response') != {'returned_none': True}):
            raise ValueError('initialization operation does not match protocol')
        index += 1
    take('tm_sync', None, {'tm_port': port, 'enabled': True})
    if index >= len(rows) or not isinstance(rows[index].get('arguments'), dict):
        raise ValueError('missing TM seed')
    seed = rows[index]['arguments'].get('seed')
    if type(seed) is not int or not 0 <= seed < 2**64:
        raise ValueError('invalid TM seed')
    take('tm_seed', None, {'tm_port': port, 'seed': seed})
    for label in traffic:
        take('autopilot', label, {'actor_id': initial_ids[label], 'enabled': True, 'tm_port': port})
    config = {}
    for label in traffic:
        if index + 1 >= len(rows):
            raise ValueError('missing TM configuration')
        lane = rows[index].get('arguments', {}).get('enabled')
        distance = rows[index+1].get('arguments', {}).get('distance')
        config[label] = {'auto_lane_change': lane, 'distance_to_leading_vehicle': distance}
        take('auto_lane_change', label, {'actor_id': initial_ids[label], 'enabled': lane})
        take('distance_to_leading_vehicle', label, {'actor_id': initial_ids[label], 'distance': distance})
        if index < len(rows) and rows[index].get('operation') == 'speed_difference':
            speed = rows[index].get('arguments', {}).get('percentage')
            config[label]['speed_difference'] = speed
            take('speed_difference', label, {'actor_id': initial_ids[label], 'percentage': speed})
    if index != len(rows):
        raise ValueError('unrecognized initialization operations')
    dummy = {'expert': {'brake': 1.0}}
    multi.validate_scenario({'map': observation['map'], 'actors': actors, 'frames': [dummy, dummy]}, 1)
    reactive.traffic_config({'actors': actors, 'tm_config': config})
    return copy.deepcopy({'map': observation['map'], 'actors': actors, 'initial_ids': initial_ids,
                          'actor_attributes': attributes, 'tm_config': config, 'tm_seed': seed, 'tm_port': port})
