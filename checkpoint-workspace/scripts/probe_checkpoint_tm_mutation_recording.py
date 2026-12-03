#!/usr/bin/env python3
"""Record explicit TM lifecycle calls and replay their controlled projection.

This mutates and reloads a dedicated server. It is not benchmark interception,
a portable CARLA snapshot, or proof that hidden controller state is serialized.
"""
import argparse
import json
from pathlib import Path

import carla
import checkpoint_tm_mutation_recorder as capture
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import multi_vehicle_physics_checkpoint as multi
from probe_checkpoint_tm_lifecycle import build_journal, first_difference


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    actors, tm, recorder, catalog, specs = {}, None, None, None, None
    report = {'scope': 'controlled observed TM mutation prefix projection', 'success': False, 'error': None,
              'limitations': ['not a Bench2Drive scenario or policy rollout',
                 'only explicitly routed lifecycle operations are observed',
                 'initial actor creation and setup are outside this recording',
                 'control responses do not prove the physics input or hidden controller state',
                 'void return values do not expose TM internal state',
                 'no sensor queues, contact or ScenarioRunner state are restored',
                 'the projected journal depends on the controlled caller owning all relevant mutations']}
    try:
        print('Recording controlled lifecycle mutations...', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, 'Town02', args.tm_port, 0)
        episode, weather = world.id, common.get_weather(world)
        source_props = fixed_props.canonical(guard['records'])
        planned = build_journal(world, specs, close_following=True)
        catalog, _ = lifecycle.validate_journal(planned)
        initial_ids = {label: actors[label].id for label in planned['initial']}
        recorder = capture.MutationRecorder(world)
        source = []
        for item in planned['frames']:
            recorder.begin_tick(item['control'])
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'], item['events'], recorder.invoke)
            recorder.apply_control_and_tick(client, actors['expert'])
            source.append(reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog)))
        trace = recorder.export()
        (args.output_dir / 'mutation_observations.json').write_text(json.dumps(trace, indent=2, allow_nan=False) + '\n')
        if trace['schema'] != 'controlled-tm-mutation-observations-v2':
            raise RuntimeError('control batch evidence is missing')
        journal = capture.derive_controlled_journal(trace, planned['actors'], planned['initial'], initial_ids,
                                                    planned['tm_config'], args.tm_port)
        if journal != planned:
            raise RuntimeError('captured operations did not project to the intended controlled journal')
        (args.output_dir / 'projected_journal.json').write_text(json.dumps(journal, indent=2, allow_nan=False) + '\n')
        boundary = source[-1]
        suffix = []
        for _ in range(60):
            multi.step(client, world, actors, {'expert': {'brake': 1.0}})
            suffix.append(reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog)))
        reactive.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog))
        actors, tm = {}, None
        print('Replaying the operation-derived controlled prefix...', flush=True)
        initial_specs = [spec for spec in journal['actors'] if spec['id'] in journal['initial']]
        config = {label: journal['tm_config'][label] for label in journal['initial'] if label != 'expert'}
        world, guard, specs, actors, tm = reactive.setup(client, 'Town02', args.tm_port, 0, initial_specs, weather, config)
        if world.id == episode or fixed_props.canonical(guard['records']) != source_props:
            raise RuntimeError('fresh episode or fixed props differ')
        catalog, expected = lifecycle.validate_journal(journal)
        replay = []
        for item in journal['frames']:
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, journal['tm_config'], item['events'])
            multi.step(client, world, actors, {'expert': item['control']})
            replay.append(reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog)))
        if set(actors) != expected:
            raise RuntimeError('replayed actor set differs')
        replay_suffix = []
        for _ in range(60):
            multi.step(client, world, actors, {'expert': {'brake': 1.0}})
            replay_suffix.append(reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog)))
        prefix_diff = first_difference(source, replay)
        boundary_diff = first_difference(boundary, replay[-1])
        suffix_diff = first_difference(suffix, replay_suffix)
        report.update(source_episode=episode, replay_episode=world.id, recorded_ticks=len(trace['ticks']),
            recorded_operations=len(trace['operations']), control_batches=len(trace['ticks']),
            all_control_batch_responses_ok=all(tick['control_batch']['response_errors'] == [''] for tick in trace['ticks']),
            observed_ego_brake_values=sorted({tick['control_batch']['observed_control']['brake'] for tick in trace['ticks']}),
            operations=[row['operation'] for row in trace['operations']],
            projected_events=[{'tick': i+1, **event} for i, frame in enumerate(journal['frames']) for event in frame['events']],
            prefix_first_difference=prefix_diff, boundary_first_difference=boundary_diff,
            continuation_ticks=len(suffix), continuation_first_difference=suffix_diff)
        if prefix_diff is not None or boundary_diff is not None or suffix_diff is not None:
            raise RuntimeError('operation-derived replay differs from the source')
        report['success'] = True
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        if recorder is not None and not (args.output_dir / 'mutation_observations.json').exists():
            partial = {'operations': recorder.operations, 'ticks': recorder.ticks, 'pending': recorder.pending,
                       'failed': recorder.failed}
            (args.output_dir / 'partial_mutations.json').write_text(json.dumps(partial, indent=2, allow_nan=False) + '\n')
        try:
            if actors:
                reactive.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog) if catalog else None)
            client.get_world().apply_settings(original)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Recorded operation projection reproduced the controlled continuation.', flush=True)


if __name__ == '__main__':
    main()
