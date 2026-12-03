#!/usr/bin/env python3
"""Reconstruct a verified controlled sensor recipe on a dedicated server."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess

import carla
import cv2
import numpy as np
import checkpoint_vad_sensor_experiment as experiment
import checkpoint_tm_prefix_reconstruction as reactive
from probe_checkpoint_vad_fresh_episode import close_sensors, first_difference, start_sensors, step


def read_source(path):
    """Verify recorded inputs before connecting to or changing a server."""
    path = Path(path)
    report = json.loads((path / 'report.json').read_text())
    if report.get('success') is not True or report.get('scope') != 'controlled Town02 reactive prefix, fresh-episode reconstruction':
        raise ValueError('source report is not an accepted controlled experiment')
    blobs = {}
    for name, key in [('checkpoint_recipe.json', 'recipe_sha256'),
                      ('source_reference.json', 'source_reference_sha256'),
                      ('continuation_actions.json', 'continuation_actions_sha256')]:
        data = (path / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != report.get(key):
            raise ValueError('source digest mismatch: ' + name)
        blobs[name] = data
    recipe = json.loads(blobs['checkpoint_recipe.json'])
    experiment.validate_recipe(recipe)
    reference = json.loads(blobs['source_reference.json'])
    actions = json.loads(blobs['continuation_actions.json'])
    if (not isinstance(reference, list) or not reference or not isinstance(actions, list) or
            len(reference) != len(actions) or len(actions) != report.get('continuation_ticks')):
        raise ValueError('source actions and reference frames do not match')
    source_frame = report.get('checkpoint_source_frame')
    if type(source_frame) is not int or any(not isinstance(row, dict) or
            row.get('source_frame') != source_frame + index + 1 or
            not isinstance(row.get('state'), dict) or not isinstance(row.get('navigation'), dict)
            for index, row in enumerate(reference)):
        raise ValueError('source frames are absent or nonconsecutive')
    reactive.validate_prefix(actions, recipe['map'], recipe['actors'])
    return report, recipe, reference, actions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    source_report, recipe, reference, actions = read_source(args.source)
    source_video = args.source / 'source_vs_reconstructed.mp4'
    source_video_hash = hashlib.sha256(source_video.read_bytes()).hexdigest()
    video = cv2.VideoCapture(str(source_video))
    if not video.isOpened() or int(video.get(cv2.CAP_PROP_FRAME_COUNT)) != source_report['video_source_history_frames'] + len(actions):
        raise ValueError('source comparison video is missing or has unexpected length')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    actors, tm, sensors, specs = {}, None, {}, recipe['actors']
    process = None
    report = {'scope': 'separate-process controlled Town02 replay from saved sensor recipe',
        'success': False, 'error': None, 'sensor_queues_restored': False,
        'source_recipe_sha256': source_report['recipe_sha256'],
        'source_reference_sha256': source_report['source_reference_sha256'],
        'source_actions_sha256': source_report['continuation_actions_sha256'],
        'source_video_sha256_at_replay': source_video_hash,
        'limitations': ['not a VAD rollout or Bench2Drive scenario',
            'replays the recorded prefix rather than serializing TM internals',
            'sensor queues, camera pixels, actor lifecycle, contacts and ScenarioRunner state are not restored',
            'source video is re-encoded and not used for state acceptance',
            'speed is a forward-velocity projection, not the benchmark speedometer thread']}
    try:
        print('Reconstructing from the validated saved recipe...', flush=True)
        world, actors, tm, sensors, queues, _ = experiment.reconstruct(
            client, recipe, args.tm_port, start_sensors=start_sensors, replay_tick=step, close_sensors=close_sensors)
        if world.id == source_report['source_episode']:
            raise RuntimeError('reconstruction did not create a fresh episode')
        process = subprocess.Popen(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo',
            '-pix_fmt', 'bgr24', '-s', '1600x450', '-r', '20', '-i', '-', '-c:v', 'libx264',
            '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
            '-an', str(args.output_dir / 'source_vs_saved_replay.mp4')], stdin=subprocess.PIPE)
        for _ in range(source_report['video_source_history_frames']):
            ok, frame = video.read()
            if not ok or frame.shape != (450, 1600, 3):
                raise RuntimeError('cannot decode source history video')
            process.stdin.write(frame.tobytes())
        replay, distances, image_errors = [], [], []
        print('Comparing the saved 60-tick continuation...', flush=True)
        for action in actions:
            row, jpeg = step(client, world, actors, action, queues, capture_front=True)
            replay.append(row)
            distances.append(row['distance_m'])
            ok, frame = video.read()
            image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if not ok or frame.shape != (450, 1600, 3) or image is None or image.shape != (900, 1600, 3):
                raise RuntimeError('cannot decode comparison camera frame')
            source_tile = frame[:, :800].copy()
            replay_tile = cv2.resize(image, (800, 450), interpolation=cv2.INTER_AREA)
            image_errors.append(float(np.abs(source_tile[26:].astype(np.int16) - replay_tile[26:].astype(np.int16)).mean()))
            cv2.rectangle(replay_tile, (0, 0), (500, 26), (0, 0, 0), -1)
            cv2.putText(replay_tile, 'SAVED-RECIPE REPLAY', (8, 19), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
            process.stdin.write(np.hstack((source_tile, replay_tile)).tobytes())
        process.stdin.close()
        status = process.wait()
        process = None
        if status:
            raise RuntimeError('ffmpeg failed with status {}'.format(status))
        state_difference = first_difference([x['state'] for x in reference], [x['state'] for x in replay])
        nav_errors = {name: [max(abs(a['navigation'][name][index] - b['navigation'][name][index])
                                for a, b in zip(reference, replay))
                            for index in range(len(reference[0]['navigation'][name]))]
                      for name in ('GPS', 'IMU', 'SPEED')}
        report.update(reconstructed_episode=world.id, boundary_exact=True, prefix_ticks=len(recipe['prefix']),
            continuation_ticks=len(actions), min_vehicle_center_distance_m=min(distances),
            same_controls_sampled_state_exact=state_difference is None, first_state_difference=state_difference,
            navigation_max_absolute_error_components=nav_errors,
            navigation_component_units={'GPS': ['deg', 'deg', 'm'],
                'IMU': ['m/s^2', 'm/s^2', 'm/s^2', 'rad/s', 'rad/s', 'rad/s', 'rad'], 'SPEED': ['m/s']},
            front_camera_mean_absolute_error_0_255=sum(image_errors) / len(image_errors),
            front_camera_error_note='source video panel vs JPEG-decoded replay at 800x450; not used for acceptance',
            video='source_vs_saved_replay.mp4')
        if state_difference is not None:
            raise RuntimeError('sampled continuation differs from the saved reference')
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
                reactive.close(tm, actors, args.tm_port, reactive.traffic_labels(specs))
            client.get_world().apply_settings(original)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Saved-recipe fresh-server continuation matched.', flush=True)


if __name__ == '__main__':
    main()
