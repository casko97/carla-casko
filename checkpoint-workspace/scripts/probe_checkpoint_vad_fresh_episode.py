#!/usr/bin/env python3
"""Compare a controlled source with a fresh-episode reconstruction.

This mutating research probe reloads a dedicated server, creates and destroys
actors, and applies controls. It does not run VAD or a Bench2Drive scenario.
"""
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
import checkpoint_navigation_experiment as navigation
import checkpoint_scenario_bundle as common
import multi_vehicle_physics_checkpoint as multi
from probe_checkpoint_vad_sensor_experiment import first_difference, start_sensors


def close_sensors(sensors):
    for sensor in sensors.values():
        sensor.stop()
        sensor.destroy()


def step(client, world, actors, action, queues, capture_front=False):
    multi.step(client, world, actors, {'expert': action})
    frame = world.get_snapshot().frame
    front, nav = None, {}
    for name, items in queues.items():
        while True:
            data = items.get(timeout=60)
            if data.frame > frame:
                raise RuntimeError('{} skipped frame {}'.format(name, frame))
            if data.frame != frame:
                continue
            if name.startswith('CAM_') and (data.width, data.height) != (1600, 900):
                raise RuntimeError('{} dimensions differ'.format(name))
            if name == 'bev' and (data.width, data.height) != (512, 512):
                raise RuntimeError('overhead dimensions differ')
            if name == 'GPS':
                nav[name] = [data.latitude, data.longitude, data.altitude]
            elif name == 'IMU':
                nav[name] = [data.accelerometer.x, data.accelerometer.y, data.accelerometer.z,
                             data.gyroscope.x, data.gyroscope.y, data.gyroscope.z, data.compass]
            elif name == 'CAM_FRONT' and capture_front:
                image = np.frombuffer(data.raw_data, dtype=np.uint8).reshape(data.height, data.width, 4)[:, :, :3]
                ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    raise RuntimeError('front camera JPEG encoding failed')
                front = encoded.tobytes()
            break
    nav['SPEED'] = [navigation.forward_speed(actors['expert'])]
    if any(not math.isfinite(value) for values in nav.values() for value in values):
        raise RuntimeError('non-finite navigation observation')
    state = reactive.boundary(world, actors, ['traffic'])
    distance = math.dist(state['vehicles']['expert']['location'], state['vehicles']['traffic']['location'])
    if distance < 6.0:
        raise RuntimeError('vehicles approached within the controlled six-metre guard')
    return {'state': state, 'navigation': nav, 'distance_m': distance}, front


def write_video(history, source, replay, output):
    if not source or len(source) != len(replay) or output.exists():
        raise ValueError('invalid comparison frames or existing output')
    process = subprocess.Popen(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo',
        '-pix_fmt', 'bgr24', '-s', '1600x450', '-r', '20', '-i', '-', '-c:v', 'libx264',
        '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
        '-an', str(output)], stdin=subprocess.PIPE)
    errors = []
    try:
        frames = [(frame, None) for frame in history] + list(zip(source, replay))
        for before, after in frames:
            a = cv2.imdecode(np.frombuffer(before, dtype=np.uint8), cv2.IMREAD_COLOR)
            b = (cv2.imdecode(np.frombuffer(after, dtype=np.uint8), cv2.IMREAD_COLOR)
                 if after is not None else None)
            if a is None or a.shape != (900, 1600, 3) or (after is not None and (b is None or b.shape != a.shape)):
                raise RuntimeError('invalid front-camera image')
            if b is not None:
                errors.append(float(np.abs(a.astype(np.int16) - b.astype(np.int16)).mean()))
            else:
                b = np.zeros_like(a)
            tiles = []
            right_label = 'FRESH-EPISODE RECONSTRUCTION' if after is not None else 'PRE-ANCHOR: SOURCE ONLY'
            for image, label in ((a, 'SOURCE'), (b, right_label)):
                image = cv2.resize(image, (800, 450), interpolation=cv2.INTER_AREA)
                cv2.rectangle(image, (0, 0), (500, 26), (0, 0, 0), -1)
                cv2.putText(image, label, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
                tiles.append(image)
            process.stdin.write(np.hstack(tiles).tobytes())
    finally:
        process.stdin.close()
        status = process.wait()
    if status:
        raise RuntimeError('ffmpeg failed with status {}'.format(status))
    return {'mean_absolute_error_0_255': sum(errors) / len(errors),
            'max_frame_mean_absolute_error_0_255': max(errors),
            'note': 'JPEG-decoded front images; pixel equality is not an acceptance criterion'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    world, actors, tm, sensors, specs = None, {}, None, {}, None
    report = {'scope': 'controlled Town02 reactive prefix, fresh-episode reconstruction',
              'success': False, 'error': None, 'sensor_queues_restored': False,
              'limitations': ['not a VAD rollout or Bench2Drive scenario',
                  'replays the recorded prefix; does not serialize TM internals',
                  'no ScenarioRunner state, actor lifecycle changes or contact',
                  'sensor queues and camera pixels are not restored',
                  'speed is a forward-velocity projection, not the benchmark speedometer thread']}
    try:
        print('Creating source episode and sensor suite...', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, 'Town02', args.tm_port, 0)
        source_episode = world.id
        weather = common.get_weather(world)
        sensors, queues = start_sensors(world, actors['expert'])
        prefix = [{'brake': 1.0} for _ in range(21)]
        distances, prefix_frames = [], []
        for action in prefix:
            row, pixels = step(client, world, actors, action, queues, capture_front=True)
            distances.append(row['distance_m'])
            prefix_frames.append(pixels)
        source_frame = world.get_snapshot().frame
        recipe, _ = experiment.prepare_running_checkpoint(client, world, tm, actors, guard, specs, 0,
                                                           prefix, weather, sensors)
        if world.get_snapshot().frame != source_frame:
            raise RuntimeError('source checkpoint capture advanced the world')
        recipe_bytes = (json.dumps(recipe, sort_keys=True, allow_nan=False) + '\n').encode('utf-8')
        (args.output_dir / 'checkpoint_recipe.json').write_bytes(recipe_bytes)
        actions = [{'throttle': .35} for _ in range(60)]
        action_bytes = (json.dumps(actions, sort_keys=True, allow_nan=False) + '\n').encode('utf-8')
        (args.output_dir / 'continuation_actions.json').write_bytes(action_bytes)
        source, source_frames = [], []
        print('Recording 60 source continuation ticks...', flush=True)
        for action in actions:
            row, pixels = step(client, world, actors, action, queues, capture_front=True)
            row['source_frame'] = world.get_snapshot().frame
            source.append(row)
            source_frames.append(pixels)
            distances.append(row['distance_m'])
        reference_bytes = (json.dumps(source, indent=2, allow_nan=False) + '\n').encode('utf-8')
        (args.output_dir / 'source_reference.json').write_bytes(reference_bytes)
        close_sensors(sensors)
        sensors = {}
        reactive.close(tm, actors, args.tm_port, reactive.traffic_labels(specs))
        actors, tm = {}, None
        print('Reloading the world and replaying the recorded prefix...', flush=True)
        world, actors, tm, sensors, queues, _ = experiment.reconstruct(
            client, recipe, args.tm_port, start_sensors=start_sensors, replay_tick=step, close_sensors=close_sensors)
        if world.id == source_episode:
            raise RuntimeError('reconstruction did not create a fresh episode')
        print('Recording 60 reconstructed continuation ticks...', flush=True)
        replay, replay_frames = [], []
        for action in actions:
            row, pixels = step(client, world, actors, action, queues, capture_front=True)
            replay.append(row)
            replay_frames.append(pixels)
            distances.append(row['distance_m'])
        state_difference = first_difference([x['state'] for x in source], [x['state'] for x in replay])
        nav_errors = {name: [max(abs(a['navigation'][name][index] - b['navigation'][name][index])
                                 for a, b in zip(source, replay))
                             for index in range(len(source[0]['navigation'][name]))]
                      for name in ('GPS', 'IMU', 'SPEED')}
        rgb = write_video(prefix_frames[:-1], source_frames, replay_frames,
                          args.output_dir / 'source_vs_reconstructed.mp4')
        report.update(source_episode=source_episode, reconstructed_episode=world.id,
            checkpoint_source_frame=source_frame, reconstructed_boundary_exact=True,
            prefix_ticks=len(prefix), video_source_history_frames=len(prefix_frames) - 1,
            continuation_ticks=len(actions),
            sensor_names=sorted(sensors), min_vehicle_center_distance_m=min(distances),
            recipe_sha256=hashlib.sha256(recipe_bytes).hexdigest(),
            source_reference_sha256=hashlib.sha256(reference_bytes).hexdigest(),
            continuation_actions_sha256=hashlib.sha256(action_bytes).hexdigest(),
            same_controls_sampled_state_exact=state_difference is None,
            first_state_difference=state_difference, navigation_max_absolute_error_components=nav_errors,
            navigation_component_units={'GPS': ['deg', 'deg', 'm'],
                'IMU': ['m/s^2', 'm/s^2', 'm/s^2', 'rad/s', 'rad/s', 'rad/s', 'rad'],
                'SPEED': ['m/s']},
            front_camera_error=rgb, video='source_vs_reconstructed.mp4')
        if state_difference is not None:
            raise RuntimeError('sampled continuation differs after fresh-episode reconstruction')
        report['success'] = True
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if sensors:
                close_sensors(sensors)
            if actors:
                reactive.close(tm, actors, args.tm_port, reactive.traffic_labels(specs))
            client.get_world().apply_settings(original)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Fresh-episode controlled continuation matched.', flush=True)


if __name__ == '__main__':
    main()
