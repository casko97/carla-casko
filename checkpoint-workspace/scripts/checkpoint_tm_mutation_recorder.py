"""In-memory operation trace for an explicitly controlled TM lifecycle experiment.

Only calls routed through this recorder are observed. This is diagnostic
instrumentation, not a simulator snapshot or a complete benchmark journal.
"""
import copy
import json
import math
import threading


def _make_control_command(actor_id, requested):
    import carla
    return carla.command.ApplyVehicleControl(actor_id, carla.VehicleControl(**requested))


def _valid_observed_control(requested, observed):
    numeric = ('throttle', 'steer', 'brake')
    flags = ('hand_brake', 'reverse', 'manual_gear_shift')
    if not isinstance(requested, dict) or not isinstance(observed, dict) or set(observed) != set(numeric + flags + ('gear',)):
        return False
    if any(type(observed[name]) not in (int, float) or not math.isfinite(observed[name]) for name in numeric):
        return False
    if any(type(observed[name]) is not bool for name in flags) or type(observed['gear']) is not int:
        return False
    for name, value in requested.items():
        if name in numeric:
            if type(value) not in (int, float) or not math.isfinite(value) or abs(observed[name] - value) > 1e-5:
                return False
        elif name in flags:
            if type(value) is not bool or observed[name] != value:
                return False
        elif name == 'gear':
            if type(value) is not int or observed[name] != value:
                return False
        else:
            return False
    return True


class MutationRecorder:
    def __init__(self, world):
        self.world = world
        self.owner = threading.get_ident()
        self.operations = []
        self.ticks = []
        self.pending = None
        self.failed = False

    def _check(self):
        if self.failed:
            raise RuntimeError('mutation recorder is invalid after an error')
        if threading.get_ident() != self.owner:
            self.failed = True
            raise RuntimeError('mutation recorder requires a single owner thread')

    def _frame(self):
        try:
            return self.world.get_snapshot().frame
        except Exception:
            self.failed = True
            raise

    def begin_tick(self, control):
        self._check()
        if self.pending is not None:
            self.failed = True
            raise RuntimeError('previous recorded tick is unfinished')
        # Reject malformed or non-finite arguments before any simulator mutation.
        control = json.loads(json.dumps(control, allow_nan=False))
        self.pending = {'frame_before': self._frame(), 'requested_control': control,
                        'operation_start': len(self.operations)}

    def invoke(self, operation, label, arguments, action):
        self._check()
        if self.pending is None:
            self.failed = True
            raise RuntimeError('operation outside a recorded tick')
        arguments = json.loads(json.dumps(arguments, allow_nan=False))
        before = self._frame()
        if before != self.pending['frame_before']:
            self.failed = True
            raise RuntimeError('world advanced before recorded operation')
        row = {'sequence': len(self.operations), 'frame_before': before, 'operation': operation,
               'label': label, 'arguments': arguments}
        try:
            result = action()
            if operation == 'spawn':
                actor = result[label]
                response = {'actor_id': actor.id, 'actor_type': actor.type_id}
            elif isinstance(result, bool):
                response = {'returned_bool': result}
            elif result is None:
                response = {'returned_none': True}
            else:
                raise TypeError('unsupported result for recorded operation')
            row['response'] = response
        except Exception as exc:
            self.failed = True
            row['error'] = {'type': type(exc).__name__, 'message': str(exc)}
            try:
                row['frame_after'] = self._frame()
            except Exception as snapshot_error:
                row['frame_after_error'] = str(snapshot_error)
            self.operations.append(row)
            raise
        try:
            after = self._frame()
        except Exception as exc:
            self.failed = True
            row['frame_after_error'] = str(exc)
            self.operations.append(row)
            raise
        row['frame_after'] = after
        self.operations.append(row)
        if after != before:
            self.failed = True
            raise RuntimeError('world advanced during recorded operation')
        if operation == 'destroy' and response != {'returned_bool': True}:
            self.failed = True
        return result

    def apply_control_and_tick(self, client, actor):
        """Submit one recorded control batch and tick exactly once.

        The batch response confirms CARLA accepted the command; the later
        observed control is a diagnostic sample, not the physics input itself.
        """
        self._check()
        if self.pending is None or 'control_batch' in self.pending:
            self.failed = True
            raise RuntimeError('control batch requires one unfinished recorded tick')
        before = self._frame()
        if before != self.pending['frame_before']:
            self.failed = True
            raise RuntimeError('world advanced before control batch')
        requested = copy.deepcopy(self.pending['requested_control'])
        batch = {'actor_id': actor.id, 'requested_control': requested, 'frame_before': before}
        self.pending['control_batch'] = batch
        try:
            command = _make_control_command(actor.id, requested)
            responses = client.apply_batch_sync([command], False)
            batch['response_errors'] = [str(response.error) for response in responses]
            batch['frame_after_response'] = self._frame()
            if len(responses) != 1 or any(response.error for response in responses):
                raise RuntimeError('control batch returned an error or wrong response count')
            if batch['frame_after_response'] != before:
                raise RuntimeError('world advanced while applying control batch')
            batch['tick_return'] = self.world.tick()
            batch['frame_after_tick'] = self._frame()
            if batch['tick_return'] != before + 1 or batch['frame_after_tick'] != batch['tick_return']:
                raise RuntimeError('control tick advanced unexpectedly')
            observed = actor.get_control()
            batch['observed_control'] = {name: getattr(observed, name) for name in
                ('throttle', 'steer', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear')}
            if self._frame() != batch['frame_after_tick']:
                raise RuntimeError('world advanced while sampling observed control')
            self.end_tick()
        except Exception as exc:
            self.failed = True
            batch['error'] = {'type': type(exc).__name__, 'message': str(exc)}
            raise

    def end_tick(self):
        self._check()
        if self.pending is None:
            self.failed = True
            raise RuntimeError('no recorded tick to finish')
        after = self._frame()
        tick = {**self.pending, 'frame_after': after, 'operation_end': len(self.operations)}
        self.ticks.append(tick)
        self.pending = None
        if after != tick['frame_before'] + 1:
            self.failed = True
            raise RuntimeError('recorded tick did not advance exactly one frame')

    def export(self):
        self._check()
        if self.pending is not None:
            raise RuntimeError('cannot export an unfinished tick')
        has_batches = ['control_batch' in tick for tick in self.ticks]
        if any(has_batches) and not all(has_batches):
            raise RuntimeError('cannot mix recorded and unrecorded control batches')
        schema = ('controlled-tm-mutation-observations-v2' if has_batches and all(has_batches) else
                  'controlled-tm-mutation-observations-v1')
        return copy.deepcopy({'schema': schema,
            'operations': self.operations, 'ticks': self.ticks,
            'replayable_journal': False,
            'limitations': ['only explicitly routed lifecycle calls are recorded',
                'initial actor creation and setup are outside this recording',
                'control batches are captured only when explicitly routed through the recorder',
                'None responses acknowledge no error in the Python call, not TM internal state',
                'same frame does not establish atomicity; failures may leave partial mutations',
                'external mutations, ScenarioRunner, sensor queues and contacts are not captured']})


def derive_controlled_journal(capture, actors, initial, initial_ids, tm_config, tm_port):
    """Project a validated controlled operation trace into the restricted replay schema.

    This checks the recorded sequence, not whether the caller captured every
    mutation. The result is not a general benchmark replay journal.
    """
    import checkpoint_tm_lifecycle_experiment as lifecycle
    if not isinstance(capture, dict) or capture.get('schema') not in ('controlled-tm-mutation-observations-v1', 'controlled-tm-mutation-observations-v2') or capture.get('replayable_journal') is not False:
        raise ValueError('unsupported mutation capture')
    operations, ticks = capture.get('operations'), capture.get('ticks')
    if not isinstance(operations, list) or not isinstance(ticks, list) or not ticks:
        raise ValueError('missing operation or tick records')
    if not isinstance(initial_ids, dict) or set(initial_ids) != set(initial) or len(set(initial_ids.values())) != len(initial_ids):
        raise ValueError('invalid initial actor IDs')
    catalog = {a['id']: a for a in actors}
    live = dict(initial_ids)
    frames, cursor, last_frame = [], 0, None
    for tick in ticks:
        start, end = tick['operation_start'], tick['operation_end']
        before, after = tick['frame_before'], tick['frame_after']
        if start != cursor or not start <= end <= len(operations) or after != before + 1 or (last_frame is not None and before != last_frame):
            raise ValueError('invalid tick or operation boundaries')
        if capture['schema'] == 'controlled-tm-mutation-observations-v2':
            control = tick.get('control_batch')
            if (not isinstance(control, dict) or control.get('actor_id') != initial_ids.get('expert') or
                    control.get('requested_control') != tick.get('requested_control') or
                    control.get('frame_before') != before or control.get('frame_after_response') != before or
                    control.get('response_errors') != [''] or control.get('tick_return') != after or
                    control.get('frame_after_tick') != after or
                    not _valid_observed_control(tick.get('requested_control'), control.get('observed_control')) or
                    'error' in control):
                raise ValueError('control batch evidence is missing or inconsistent')
        batch, events, index = operations[start:end], [], 0
        def check(record, operation, label, arguments, response):
            if (record.get('sequence') != start + index or record.get('operation') != operation or
                    record.get('label') != label or record.get('arguments') != arguments or
                    record.get('response') != response or record.get('frame_before') != before or
                    record.get('frame_after') != before or 'error' in record):
                raise ValueError('operation did not match the controlled lifecycle protocol')
        while index < len(batch):
            row = batch[index]
            label = row.get('label')
            if label not in catalog or label not in tm_config:
                raise ValueError('unknown traffic actor in mutation record')
            if row.get('operation') == 'spawn':
                if label in live:
                    raise ValueError('record spawns a live actor')
                response = row.get('response', {})
                actor_id = response.get('actor_id')
                if type(actor_id) is not int or actor_id in live.values() or response.get('actor_type') != catalog[label]['blueprint']:
                    raise ValueError('spawn response does not match the actor specification')
                check(row, 'spawn', label, {'spec': catalog[label]}, {'actor_id': actor_id, 'actor_type': catalog[label]['blueprint']})
                live[label] = actor_id
                expected = [('autopilot', {'actor_id': actor_id, 'enabled': True, 'tm_port': tm_port}),
                            ('auto_lane_change', {'actor_id': actor_id, 'enabled': tm_config[label]['auto_lane_change']}),
                            ('distance_to_leading_vehicle', {'actor_id': actor_id, 'distance': tm_config[label]['distance_to_leading_vehicle']})]
                if 'speed_difference' in tm_config[label]:
                    expected.append(('speed_difference', {'actor_id': actor_id, 'percentage': tm_config[label]['speed_difference']}))
                for name, args in expected:
                    index += 1
                    if index >= len(batch):
                        raise ValueError('incomplete TM registration sequence')
                    check(batch[index], name, label, args, {'returned_none': True})
                events.append({'action': 'spawn', 'label': label})
                index += 1
            elif row.get('operation') == 'autopilot' and label in live:
                actor_id = live[label]
                check(row, 'autopilot', label, {'actor_id': actor_id, 'enabled': False, 'tm_port': tm_port}, {'returned_none': True})
                index += 1
                if index >= len(batch):
                    raise ValueError('missing destruction response')
                check(batch[index], 'destroy', label, {'actor_id': actor_id}, {'returned_bool': True})
                del live[label]
                events.append({'action': 'destroy', 'label': label})
                index += 1
            else:
                raise ValueError('unexpected lifecycle operation')
        frames.append({'events': events, 'control': tick['requested_control']})
        cursor, last_frame = end, after
    if cursor != len(operations):
        raise ValueError('operations outside recorded tick range')
    journal = {'actors': copy.deepcopy(actors), 'initial': copy.deepcopy(initial),
               'tm_config': copy.deepcopy(tm_config), 'frames': frames}
    lifecycle.validate_journal(journal)
    return journal
