#!/usr/bin/env python3
"""Replay a digest-checked controlled TM lifecycle journal on a fresh server."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

import carla
import cv2
import numpy as np
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_vad_sensor_experiment as vad_sensors
import checkpoint_fixed_props as fixed_props
import multi_vehicle_physics_checkpoint as multi
from probe_checkpoint_tm_lifecycle import first_difference, start_sensors, close_sensors, step


def read_source(path):
    """Validate persisted inputs before connecting to or reloading a server."""
    path = Path(path)
    report = json.loads((path / 'report.json').read_text())
    if (report.get('scope') not in ('controlled Town02 reactive TM lifecycle prefix with sensor suite',
                                        'controlled Town02 close-following TM lifecycle prefix with sensor suite') or
            report.get('success') is not True or type(report.get('source_episode')) is not int):
        raise ValueError('source report is not an accepted lifecycle experiment')
    blobs = {}
    for name, key in [('lifecycle_recipe.json', 'recipe_sha256'),
                      ('source_reference.json', 'source_reference_sha256'),
                      ('source_vs_reconstructed.mp4', 'source_video_sha256')]:
        data = (path / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != report.get(key):
            raise ValueError('source digest mismatch: ' + name)
        blobs[name] = data
    recipe = lifecycle.validate_recipe(json.loads(blobs['lifecycle_recipe.json']))
    reference = json.loads(blobs['source_reference.json'])
    if not isinstance(reference, dict) or set(reference) != {'prefix', 'continuation', 'actions'}:
        raise ValueError('invalid lifecycle source reference')
    prefix, continuation, actions = reference['prefix'], reference['continuation'], reference['actions']
    if (not isinstance(prefix, list) or not isinstance(continuation, list) or not isinstance(actions, list) or
            len(prefix) != len(recipe['journal']['frames']) or not continuation or
            len(continuation) != len(actions) or len(actions) != report.get('continuation_ticks')):
        raise ValueError('source reference lengths differ from the journal')
    history_frames = report.get('video_source_history_frames', len(prefix) - 1)
    if type(history_frames) is not int or history_frames != len(prefix) - 1:
        raise ValueError('source video history does not match the journal')
    report['video_source_history_inferred'] = 'video_source_history_frames' not in report
    report['video_source_history_frames'] = history_frames
    frame = report.get('source_checkpoint_frame')
    if type(frame) is not int or any(not isinstance(row, dict) or not isinstance(row.get('state'), dict) or
            not isinstance(row.get('navigation'), dict) or row.get('source_frame') != frame - len(prefix) + 1 + i
            for i, row in enumerate(prefix)) or any(not isinstance(row, dict) or
            not isinstance(row.get('state'), dict) or not isinstance(row.get('navigation'), dict) or
            row.get('source_frame') != frame + i + 1 for i, row in enumerate(continuation)):
        raise ValueError('source reference frames are invalid or nonconsecutive')
    expected_events = [{'prefix_tick': i+1, **event} for i, item in enumerate(recipe['journal']['frames'])
                       for event in item['events']]
    if expected_events != report.get('lifecycle_events'):
        raise ValueError('source report lifecycle events differ from journal')
    controls = [{'expert': action} for action in actions]
    multi.validate_scenario({'map': recipe['map'], 'actors': recipe['journal']['actors'],
                             'frames': controls + [controls[-1]]}, len(controls))
    return report, recipe, reference


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    source_report, recipe, reference = read_source(args.source)
    source_video = args.source / 'source_vs_reconstructed.mp4'
    video = cv2.VideoCapture(str(source_video))
    if not video.isOpened() or int(video.get(cv2.CAP_PROP_FRAME_COUNT)) != source_report['video_source_history_frames'] + len(reference['actions']):
        raise ValueError('source comparison video is missing or has unexpected length')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    actors, tm, sensors, specs, catalog, process = {}, None, {}, None, None, None
    report = {'scope': 'separate-process controlled TM lifecycle prefix replay', 'success': False, 'error': None,
        'recipe_sha256': source_report['recipe_sha256'], 'source_reference_sha256': source_report['source_reference_sha256'],
        'source_video_sha256': source_report['source_video_sha256'],
        'source_video_history_inferred': source_report['video_source_history_inferred'],
        'source_scope': source_report['scope'],
        'limitations': ['not a VAD rollout or Bench2Drive scenario',
            'replays commanded lifecycle events and prefix; TM internals are not serialized',
            'no lifecycle changes after the selected boundary',
            'the distance guard is not a collision detector',
            'sensor queues, camera pixels, contacts and ScenarioRunner state are not restored',
            'source video is re-encoded and not used for state acceptance',
            'speed is a forward-velocity projection, not the benchmark speedometer thread']}
    try:
        print('Reconstructing the validated lifecycle journal...', flush=True)
        journal = recipe['journal']
        initial_specs = [spec for spec in journal['actors'] if spec['id'] in journal['initial']]
        initial_tm_config = {label: journal['tm_config'][label] for label in journal['initial'] if label != 'expert'}
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            initial_specs, recipe['initial_weather'], initial_tm_config)
        if world.id == source_report['source_episode'] or fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fresh episode or fixed props differ')
        sensors, queues = start_sensors(world, actors['expert'])
        catalog, expected_alive = lifecycle.validate_journal(journal, recipe['map'])
        prefix = []
        for item in journal['frames']:
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, journal['tm_config'], item['events'])
            row, _ = step(client, world, actors, catalog, item['control'], queues)
            prefix.append(row)
        if set(actors) != expected_alive:
            raise RuntimeError('boundary actor set differs from journal')
        slot = vad_sensors.VADSensorCheckpoint(client, world, tm, actors, guard, sensors)
        frame = slot.capture()
        boundary = reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog))
        if world.get_snapshot().frame != frame or common_fingerprint(recipe) != recipe['identity']:
            raise RuntimeError('world frame or selected artifacts changed')
        prefix_difference = first_difference([row['state'] for row in reference['prefix']], [row['state'] for row in prefix])
        boundary_difference = first_difference(recipe['boundary'], boundary)
        prefix_nav_errors = {name: [max(abs(a['navigation'][name][index] - b['navigation'][name][index])
                                         for a, b in zip(reference['prefix'], prefix))
                                     for index in range(len(reference['prefix'][0]['navigation'][name]))]
                             for name in ('GPS', 'IMU', 'SPEED')}
        report.update(reconstructed_episode=world.id, prefix_first_state_difference=prefix_difference,
                      prefix_navigation_max_absolute_error_components=prefix_nav_errors,
                      boundary_first_difference=boundary_difference, boundary_exact=boundary_difference is None)
        if prefix_difference is not None or boundary_difference is not None:
            raise RuntimeError('lifecycle prefix or boundary differs from the saved source')
        process = subprocess.Popen(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo',
            '-pix_fmt', 'bgr24', '-s', '1600x450', '-r', '20', '-i', '-', '-c:v', 'libx264',
            '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
            '-an', str(args.output_dir / 'source_vs_saved_replay.mp4')], stdin=subprocess.PIPE)
        for _ in range(source_report['video_source_history_frames']):
            ok, frame_image = video.read()
            if not ok or frame_image.shape != (450, 1600, 3):
                raise RuntimeError('cannot decode source history')
            process.stdin.write(frame_image.tobytes())
        print('Comparing the saved 60-tick continuation...', flush=True)
        replay, errors = [], []
        for action in reference['actions']:
            row, jpeg = step(client, world, actors, catalog, action, queues, capture_front=True)
            replay.append(row)
            ok, source_frame = video.read()
            image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if not ok or source_frame.shape != (450, 1600, 3) or image is None or image.shape != (900, 1600, 3):
                raise RuntimeError('cannot decode comparison camera frame')
            left = source_frame[:, :800].copy()
            right = cv2.resize(image, (800, 450), interpolation=cv2.INTER_AREA)
            errors.append(float(np.abs(left[26:].astype(np.int16) - right[26:].astype(np.int16)).mean()))
            cv2.rectangle(right, (0, 0), (500, 26), (0, 0, 0), -1)
            cv2.putText(right, 'SAVED-LIFECYCLE REPLAY', (8, 19), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
            process.stdin.write(np.hstack((left, right)).tobytes())
        process.stdin.close()
        status = process.wait()
        process = None
        if status:
            raise RuntimeError('ffmpeg failed with status {}'.format(status))
        difference = first_difference([row['state'] for row in reference['continuation']], [row['state'] for row in replay])
        nav_errors = {name: [max(abs(a['navigation'][name][index] - b['navigation'][name][index])
                                for a, b in zip(reference['continuation'], replay))
                            for index in range(len(reference['continuation'][0]['navigation'][name]))]
                      for name in ('GPS', 'IMU', 'SPEED')}
        report.update(continuation_ticks=len(replay), same_controls_sampled_state_exact=difference is None,
            continuation_first_state_difference=difference, navigation_max_absolute_error_components=nav_errors,
            navigation_component_units={'GPS': ['deg', 'deg', 'm'],
                'IMU': ['m/s^2', 'm/s^2', 'm/s^2', 'rad/s', 'rad/s', 'rad/s', 'rad'], 'SPEED': ['m/s']},
            minimum_sampled_vehicle_center_distance_m=min(row['distance_m'] for rows in (prefix, replay) for row in rows),
            front_camera_mean_absolute_error_0_255=sum(errors) / len(errors),
            front_camera_error_note='source video panel vs JPEG-decoded replay at 800x450; not used for acceptance',
            video='source_vs_saved_replay.mp4')
        if difference is not None:
            raise RuntimeError('continuation differs from saved source')
        if common_fingerprint(recipe) != recipe['identity']:
            raise RuntimeError('selected artifacts changed during continuation')
        report['success'] = True
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        video.release()
        if process is not None:
            process.stdin.close()
            process.wait()
        try:
            if sensors:
                close_sensors(sensors)
            if actors:
                active = lifecycle.active_traffic(actors, catalog) if catalog else reactive.traffic_labels(specs)
                reactive.close(tm, actors, args.tm_port, active)
            client.get_world().apply_settings(original)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Saved lifecycle prefix and continuation matched.', flush=True)


def common_fingerprint(recipe):
    return lifecycle.common.fingerprint(recipe['map'])


if __name__ == '__main__':
    main()
