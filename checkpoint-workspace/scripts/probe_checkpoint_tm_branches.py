#!/usr/bin/env python3
"""Compare hold and move continuations from a controlled saved TM lifecycle prefix.

This reloads a dedicated server repeatedly. It is not a benchmark scenario,
portable simulator snapshot, or policy rollout.
"""
import argparse
import json
import math
from pathlib import Path
import subprocess

import carla
import cv2
import numpy as np
from probe_checkpoint_tm_lifecycle import close_sensors, first_difference, start_sensors, step
import checkpoint_fixed_props as fixed_props
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_vad_sensor_experiment as vad_sensors
from probe_checkpoint_tm_lifecycle_saved_replay import read_source


def navigation_errors(a, b):
    if not a or len(a) != len(b):
        raise ValueError('navigation samples must have equal nonzero lengths')
    return {name: [max(abs(x['navigation'][name][index] - y['navigation'][name][index])
                       for x, y in zip(a, b))
                   for index in range(len(a[0]['navigation'][name]))]
            for name in ('GPS', 'IMU', 'SPEED')}


def exact_navigation(errors):
    return all(value == 0.0 for values in errors.values() for value in values)


def compare_branches(hold, move):
    if not hold or len(hold) != len(move):
        raise ValueError('branches must have equal nonzero lengths')
    def controls(row):
        return row['state']['traffic_control']['traffic_new']
    def pos(row, name):
        return row['state']['vehicles'][name]['location']
    def first_change(field):
        return next((i + 1 for i, (a, b) in enumerate(zip(hold, move))
                     if abs(controls(a)[field] - controls(b)[field]) > 1e-5), None)
    return {
        'first_tm_throttle_difference_tick': first_change('throttle'),
        'first_tm_brake_difference_tick': first_change('brake'),
        'max_tm_throttle_difference': max(abs(controls(a)['throttle'] - controls(b)['throttle']) for a, b in zip(hold, move)),
        'max_tm_brake_difference': max(abs(controls(a)['brake'] - controls(b)['brake']) for a, b in zip(hold, move)),
        'max_ego_position_difference_m': max(math.dist(pos(a, 'expert'), pos(b, 'expert')) for a, b in zip(hold, move)),
        'max_tm_position_difference_m': max(math.dist(pos(a, 'traffic_new'), pos(b, 'traffic_new')) for a, b in zip(hold, move)),
        'minimum_center_distance_m': {name: min(row['distance_m'] for row in rows)
                                      for name, rows in (('hold', hold), ('move', move))},
    }


def write_video(history, hold_frames, move_frames, hold, move, path):
    if len(hold_frames) != len(move_frames) or len(hold) != len(move) or len(hold) != len(hold_frames):
        raise ValueError('branch frames and measurements differ in length')
    command = ['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', '1024x512',
               '-r', '20', '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '18',
               '-pix_fmt', 'yuv420p', '-movflags', '+faststart', '-an', str(path)]
    proc = subprocess.Popen(command, stdin=subprocess.PIPE)
    try:
        pairs = [(frame, None, None, None, None) for frame in history] + [
            (a, b, x, y, i + 1) for i, (a, b, x, y) in enumerate(zip(hold_frames, move_frames, hold, move))]
        for left_raw, right_raw, left_row, right_row, index in pairs:
            def decode(raw):
                image = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is None or image.shape != (512, 512, 3):
                    raise RuntimeError('invalid overhead camera image')
                return image
            left = decode(left_raw)
            right = decode(right_raw) if right_raw is not None else np.zeros_like(left)
            for image, row, label in ((left, left_row, 'HOLD EGO'), (right, right_row, 'MOVE EGO')):
                cv2.rectangle(image, (0, 0), (512, 52), (0, 0, 0), -1)
                text = label if row is not None else ('PREFIX: HOLD RECONSTRUCTION' if image is left else 'NO BRANCH YET')
                cv2.putText(image, text, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
                if row is not None:
                    tm = row['state']['traffic_control']['traffic_new']
                    text = 'tick {}  dist {:.1f}m  TM throttle {:.2f} brake {:.2f}'.format(index, row['distance_m'], tm['throttle'], tm['brake'])
                    cv2.putText(image, text, (6, 40), cv2.FONT_HERSHEY_SIMPLEX, .42, (255, 255, 255), 1)
            proc.stdin.write(np.hstack((left, right)).tobytes())
    finally:
        proc.stdin.close()
        code = proc.wait()
    if code:
        raise RuntimeError('ffmpeg failed with status {}'.format(code))


def run_branch(client, recipe, reference, source_episode, tm_port, action, include_images):
    journal = recipe['journal']
    initial = [spec for spec in journal['actors'] if spec['id'] in journal['initial']]
    config = {name: journal['tm_config'][name] for name in journal['initial'] if name != 'expert'}
    actors, sensors, tm, catalog = {}, {}, None, None
    try:
        world, guard, _, actors, tm = reactive.setup(client, recipe['map'], tm_port, recipe['tm_seed'],
                                                      initial, recipe['initial_weather'], config)
        if world.id == source_episode or fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('episode or fixed props differ from saved source')
        sensors, queues = start_sensors(world, actors['expert'])
        catalog, expected = lifecycle.validate_journal(journal, recipe['map'])
        prefix, history = [], []
        for item in journal['frames']:
            lifecycle.apply_events(world, actors, tm, tm_port, catalog, journal['tm_config'], item['events'])
            row, image = step(client, world, actors, catalog, item['control'], queues,
                              capture_front=include_images, capture_camera='bev')
            prefix.append(row)
            if include_images:
                history.append(image)
        if set(actors) != expected:
            raise RuntimeError('boundary actor set differs')
        slot = vad_sensors.VADSensorCheckpoint(client, world, tm, actors, guard, sensors)
        frame = slot.capture()
        boundary = reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog))
        if world.get_snapshot().frame != frame or lifecycle.common.fingerprint(recipe['map']) != recipe['identity']:
            raise RuntimeError('frame or selected artifact changed at checkpoint')
        diff = first_difference([row['state'] for row in reference['prefix']], [row['state'] for row in prefix])
        boundary_diff = first_difference(recipe['boundary'], boundary)
        prefix_nav = navigation_errors(reference['prefix'], prefix)
        if diff is not None or boundary_diff is not None or not exact_navigation(prefix_nav):
            raise RuntimeError('saved prefix, boundary, or navigation differs: {}'.format(
                {'prefix': diff, 'boundary': boundary_diff, 'navigation': prefix_nav}))
        rows, images = [], []
        for _ in reference['actions']:
            row, image = step(client, world, actors, catalog, action, queues,
                              capture_front=include_images, capture_camera='bev')
            rows.append(row)
            if include_images:
                images.append(image)
        if lifecycle.common.fingerprint(recipe['map']) != recipe['identity']:
            raise RuntimeError('selected artifact changed during branch')
        return {'episode': world.id, 'checkpoint_frame': frame, 'prefix_navigation_error': prefix_nav,
                'prefix_first_difference': diff, 'boundary_first_difference': boundary_diff,
                'rows': rows, 'images': images, 'history': history}
    finally:
        if sensors:
            close_sensors(sensors)
        if actors:
            reactive.close(tm, actors, tm_port, lifecycle.active_traffic(actors, catalog) if catalog else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    source_report, recipe, reference = read_source(args.source)
    if source_report['scope'] != 'controlled Town02 close-following TM lifecycle prefix with sensor suite':
        raise ValueError('requires the stopped-ego close-following source')
    if any(action != {'brake': 1.0} for action in reference['actions']):
        raise ValueError('source continuation is not the expected stationary control')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    report = {'scope': 'controlled saved TM lifecycle hold versus move', 'success': False, 'error': None,
              'recipe_sha256': source_report['recipe_sha256'], 'source_reference_sha256': source_report['source_reference_sha256'],
              'limitations': ['not a VAD policy or Bench2Drive scenario', 'prefix replay, not serialized TM internals',
                'no lifecycle changes after the boundary', 'center-distance guard is not a collision detector',
                'no contact, sensor queue or ScenarioRunner state restoration', 'overhead camera attached to ego, not pixel-exact']}
    try:
        runs = {}
        for name, action, images in (('hold', {'brake': 1.0}, True), ('move', {'throttle': .6}, True),
                                     ('move_repeat', {'throttle': .6}, False)):
            print('Reconstructing and running {} branch...'.format(name), flush=True)
            runs[name] = run_branch(client, recipe, reference, source_report['source_episode'], args.tm_port, action, images)
            (args.output_dir / (name + '_states.json')).write_text(json.dumps(runs[name]['rows'], indent=2, allow_nan=False) + '\n')
        if len({run['episode'] for run in runs.values()}) != len(runs):
            raise RuntimeError('branch episodes are not distinct')
        hold, move, repeat = (runs[name]['rows'] for name in ('hold', 'move', 'move_repeat'))
        hold_diff = first_difference([row['state'] for row in reference['continuation']], [row['state'] for row in hold])
        move_diff = first_difference([row['state'] for row in move], [row['state'] for row in repeat])
        hold_nav = navigation_errors(reference['continuation'], hold)
        repeat_nav = navigation_errors(move, repeat)
        report.update(episodes={name: run['episode'] for name, run in runs.items()},
                      boundary_frames={name: run['checkpoint_frame'] for name, run in runs.items()},
                      checkpoint_boundary_exact=True, prefix_navigation_error={name: run['prefix_navigation_error'] for name, run in runs.items()},
                      hold_vs_saved_state_first_difference=hold_diff, hold_vs_saved_navigation_error=hold_nav,
                      move_repeat_state_first_difference=move_diff, move_repeat_navigation_error=repeat_nav,
                      ticks=len(move), hold_action={'brake': 1.0}, move_action={'throttle': .6},
                      interaction=compare_branches(hold, move))
        if hold_diff is not None or move_diff is not None or not exact_navigation(hold_nav) or not exact_navigation(repeat_nav):
            raise RuntimeError('hold or repeated move branch did not match reference')
        write_video(runs['hold']['history'][:-1], runs['hold']['images'], runs['move']['images'],
                    hold, move, args.output_dir / 'hold_vs_move_overhead.mp4')
        report.update(video='hold_vs_move_overhead.mp4', video_source_history_frames=len(runs['hold']['history']) - 1,
                      success=True)
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            client.get_world().apply_settings(original)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Hold and repeated move validated; comparison recorded.', flush=True)


if __name__ == '__main__':
    main()
