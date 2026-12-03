#!/usr/bin/env python3
"""Compare a controlled reactive-TM lifecycle prefix across fresh episodes.

This mutating research probe reloads a dedicated server and creates/destroys
actors. It is not a Bench2Drive scenario, VAD rollout, or production recorder.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import carla
import cv2
import numpy as np
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_vad_sensor_experiment as vad_sensors
import checkpoint_navigation_experiment as navigation
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import multi_vehicle_physics_checkpoint as multi
from probe_checkpoint_vad_sensor_experiment import first_difference, start_sensors
from probe_checkpoint_vad_fresh_episode import close_sensors, write_video


def step(client, world, actors, catalog, action, queues, capture_front=False, capture_camera='CAM_FRONT'):
    if capture_camera not in ('CAM_FRONT', 'bev'):
        raise ValueError('unsupported comparison camera')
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
            elif name == capture_camera and capture_front:
                image = np.frombuffer(data.raw_data, dtype=np.uint8).reshape(data.height, data.width, 4)[:, :, :3]
                ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    raise RuntimeError('front camera JPEG encoding failed')
                front = encoded.tobytes()
            break
    nav['SPEED'] = [navigation.forward_speed(actors['expert'])]
    if any(not math.isfinite(value) for values in nav.values() for value in values):
        raise RuntimeError('non-finite navigation observation')
    boundary = reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog))
    locations = [state['location'] for state in boundary['vehicles'].values()]
    distance = min(math.dist(a, b) for i, a in enumerate(locations) for b in locations[i+1:])
    if distance < 6.0:
        raise RuntimeError('vehicles approached within the controlled six-metre guard')
    return {'state': boundary, 'navigation': nav, 'distance_m': distance}, front


def build_journal(world, specs, close_following=False):
    if close_following:
        expert = multi.spawn_transform(world, specs[0])
        yaw = math.radians(expert.rotation.yaw)
        pose = {'x': expert.location.x - 10.5 * math.cos(yaw),
                'y': expert.location.y - 10.5 * math.sin(yaw),
                'z': expert.location.z, 'pitch': expert.rotation.pitch,
                'yaw': expert.rotation.yaw, 'roll': expert.rotation.roll}
        later = {'id': 'traffic_new', 'blueprint': 'vehicle.lincoln.mkz_2020',
                 'transform': pose, 'controller': 'traffic_manager'}
    else:
        positions = [multi.spawn_transform(world, spec).location for spec in specs]
        points = world.get_map().get_spawn_points()
        candidates = [i for i, point in enumerate(points) if all(point.location.distance(p) > 60.0 for p in positions)]
        if not candidates:
            raise RuntimeError('no suitably separated spawn point')
        later = {'id': 'traffic_new', 'blueprint': 'vehicle.lincoln.mkz_2020',
                 'spawn_index': candidates[0], 'controller': 'traffic_manager'}
    actors = list(specs) + [later]
    config = {'auto_lane_change': False, 'distance_to_leading_vehicle': 6.0}
    frames = []
    for index in range(21):
        events = ([{'action': 'spawn', 'label': 'traffic_new'}] if index == 5 else
                  [{'action': 'destroy', 'label': 'traffic'}] if index == 12 else [])
        frames.append({'events': events, 'control': {'brake': 1.0}})
    journal = {'actors': actors, 'initial': ['expert', 'traffic'],
               'tm_config': {'traffic': dict(config), 'traffic_new': dict(config)}, 'frames': frames}
    lifecycle.validate_journal(journal)
    return journal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--close-following', action='store_true', help='run the controlled stopped-ego following variant')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    actors, sensors, tm, specs = {}, {}, None, None
    scope = ('controlled Town02 close-following TM lifecycle prefix with sensor suite' if args.close_following else
             'controlled Town02 reactive TM lifecycle prefix with sensor suite')
    report = {'scope': scope,
        'success': False, 'error': None,
        'limitations': ['not a VAD rollout or Bench2Drive scenario',
            'replays commanded lifecycle events and prefix; TM internals are not serialized',
            'no lifecycle changes after the selected boundary',
            'the distance guard is not a collision detector',
            'sensor queues, camera pixels, contacts and ScenarioRunner state are not restored',
            'speed is a forward-velocity projection, not the benchmark speedometer thread']}
    try:
        print('Creating source episode and lifecycle journal...', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, 'Town02', args.tm_port, 0)
        source_episode, weather = world.id, common.get_weather(world)
        journal = build_journal(world, specs, args.close_following)
        sensors, queues = start_sensors(world, actors['expert'])
        catalog, _ = lifecycle.validate_journal(journal)
        source_prefix, history = [], []
        for frame in journal['frames']:
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, journal['tm_config'], frame['events'])
            row, front = step(client, world, actors, catalog, frame['control'], queues, capture_front=True)
            row['source_frame'] = world.get_snapshot().frame
            source_prefix.append(row)
            history.append(front)
        if set(actors) != lifecycle.validate_journal(journal)[1]:
            raise RuntimeError('source boundary actor set differs')
        slot = vad_sensors.VADSensorCheckpoint(client, world, tm, actors, guard, sensors)
        source_frame = slot.capture()
        boundary = reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog))
        if world.get_snapshot().frame != source_frame:
            raise RuntimeError('capture advanced the world')
        recipe = {'schema': lifecycle.SCHEMA, 'map': 'Town02', 'identity': common.fingerprint('Town02'),
            'tm_seed': 0, 'initial_weather': weather, 'fixed_props': fixed_props.canonical(guard['records']),
            'journal': journal, 'boundary': boundary, 'experimental_cameras': vad_sensors.camera_configs(),
            'experimental_navigation': navigation.navigation_config()}
        recipe = lifecycle.validate_recipe(recipe)
        raw = (json.dumps(recipe, sort_keys=True, allow_nan=False) + '\n').encode('utf-8')
        (args.output_dir / 'lifecycle_recipe.json').write_bytes(raw)
        actions = [{'brake': 1.0} if args.close_following else {'throttle': .35} for _ in range(60)]
        source, source_frames = [], []
        print('Recording source continuation...', flush=True)
        for action in actions:
            row, front = step(client, world, actors, catalog, action, queues, capture_front=True)
            row['source_frame'] = world.get_snapshot().frame
            source.append(row)
            source_frames.append(front)
        reference_raw = (json.dumps({'prefix': source_prefix, 'continuation': source, 'actions': actions},
                                    indent=2, allow_nan=False) + '\n').encode('utf-8')
        (args.output_dir / 'source_reference.json').write_bytes(reference_raw)
        close_sensors(sensors)
        sensors = {}
        reactive.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog))
        actors, tm = {}, None
        recipe = lifecycle.validate_recipe(json.loads((args.output_dir / 'lifecycle_recipe.json').read_text()))
        print('Rebuilding lifecycle journal in a fresh episode...', flush=True)
        initial_specs = [spec for spec in recipe['journal']['actors'] if spec['id'] in recipe['journal']['initial']]
        initial_tm_config = {label: recipe['journal']['tm_config'][label]
                             for label in recipe['journal']['initial'] if label != 'expert'}
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            initial_specs, recipe['initial_weather'], initial_tm_config)
        if world.id == source_episode or fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fresh episode or fixed props differ')
        sensors, queues = start_sensors(world, actors['expert'])
        catalog, expected_alive = lifecycle.validate_journal(recipe['journal'], recipe['map'])
        replay_prefix = []
        for frame in recipe['journal']['frames']:
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, recipe['journal']['tm_config'], frame['events'])
            row, _ = step(client, world, actors, catalog, frame['control'], queues)
            replay_prefix.append(row)
        (args.output_dir / 'replayed_prefix.json').write_text(json.dumps(replay_prefix, indent=2, allow_nan=False))
        if set(actors) != expected_alive:
            raise RuntimeError('reconstructed boundary actor set differs')
        slot = vad_sensors.VADSensorCheckpoint(client, world, tm, actors, guard, sensors)
        reconstructed_frame = slot.capture()
        reconstructed_boundary = reactive.boundary(world, actors, lifecycle.active_traffic(actors, catalog))
        if world.get_snapshot().frame != reconstructed_frame:
            raise RuntimeError('reconstructed capture advanced the world')
        prefix_difference = first_difference([row['state'] for row in source_prefix],
                                             [row['state'] for row in replay_prefix])
        boundary_difference = first_difference(recipe['boundary'], reconstructed_boundary)
        prefix_nav_errors = {name: [max(abs(a['navigation'][name][index] - b['navigation'][name][index])
                                         for a, b in zip(source_prefix, replay_prefix))
                                     for index in range(len(source_prefix[0]['navigation'][name]))]
                             for name in ('GPS', 'IMU', 'SPEED')}
        report.update(source_episode=source_episode, reconstructed_episode=world.id,
            source_checkpoint_frame=source_frame, reconstructed_checkpoint_frame=reconstructed_frame,
            prefix_first_state_difference=prefix_difference, prefix_navigation_max_absolute_error_components=prefix_nav_errors,
            boundary_first_difference=boundary_difference,
            boundary_exact=boundary_difference is None, lifecycle_events=[
                {'prefix_tick': i+1, **event} for i, frame in enumerate(journal['frames']) for event in frame['events']],
            recipe_sha256=hashlib.sha256(raw).hexdigest(),
            source_reference_sha256=hashlib.sha256(reference_raw).hexdigest())
        if prefix_difference is not None or boundary_difference is not None:
            raise RuntimeError('lifecycle prefix or checkpoint boundary differs')
        print('Comparing 60 same-control continuation ticks...', flush=True)
        replay, replay_frames = [], []
        for action in actions:
            row, front = step(client, world, actors, catalog, action, queues, capture_front=True)
            replay.append(row)
            replay_frames.append(front)
        (args.output_dir / 'replayed_continuation.json').write_text(json.dumps(replay, indent=2, allow_nan=False))
        difference = first_difference([row['state'] for row in source], [row['state'] for row in replay])
        nav_errors = {name: [max(abs(a['navigation'][name][index] - b['navigation'][name][index])
                                 for a, b in zip(source, replay))
                             for index in range(len(source[0]['navigation'][name]))]
                      for name in ('GPS', 'IMU', 'SPEED')}
        image_errors = write_video(history[:-1], source_frames, replay_frames,
                                   args.output_dir / 'source_vs_reconstructed.mp4')
        report.update(continuation_ticks=len(actions), continuation_first_state_difference=difference,
            same_controls_sampled_state_exact=difference is None, navigation_max_absolute_error_components=nav_errors,
            navigation_component_units={'GPS': ['deg', 'deg', 'm'],
                'IMU': ['m/s^2', 'm/s^2', 'm/s^2', 'rad/s', 'rad/s', 'rad/s', 'rad'], 'SPEED': ['m/s']},
            minimum_sampled_vehicle_center_distance_m=min(row['distance_m'] for rows in
                (source_prefix, replay_prefix, source, replay) for row in rows),
            front_camera_error=image_errors, video='source_vs_reconstructed.mp4',
            video_source_history_frames=len(history) - 1,
            source_video_sha256=hashlib.sha256((args.output_dir / 'source_vs_reconstructed.mp4').read_bytes()).hexdigest(),
            source_displacement_m={label: math.dist(source[0]['state']['vehicles'][label]['location'],
                                                   source[-1]['state']['vehicles'][label]['location'])
                                   for label in sorted(source[0]['state']['vehicles'])})
        if difference is not None:
            raise RuntimeError('continuation differs after lifecycle reconstruction')
        if common.fingerprint(recipe['map']) != recipe['identity']:
            raise RuntimeError('selected artifact fingerprint changed')
        report['success'] = True
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if sensors:
                close_sensors(sensors)
            if actors:
                active = lifecycle.active_traffic(actors, catalog) if 'catalog' in locals() else reactive.traffic_labels(specs)
                reactive.close(tm, actors, args.tm_port, active)
            client.get_world().apply_settings(original)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Controlled lifecycle reconstruction matched.', flush=True)


if __name__ == '__main__':
    main()
