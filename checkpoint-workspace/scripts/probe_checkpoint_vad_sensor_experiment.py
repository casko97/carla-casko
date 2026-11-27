#!/usr/bin/env python3
"""Test guarded sensor-attached same-episode replay on a dedicated server.

The probe loads Town02, spawns actors, ticks, captures and restores checkpoint
slots, then destroys actors. Never run it on a shared server.
"""
import argparse
import json
import math
from pathlib import Path
import queue
import subprocess

import carla
import cv2
import numpy as np
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_vad_sensor_experiment as experiment
import checkpoint_scenario_bundle as common
import multi_vehicle_physics_checkpoint as multi


def first_difference(a, b, path=''):
    if type(a) is not type(b):
        return {'path': path, 'source': str(a), 'replay': str(b)}
    if isinstance(a, dict):
        if set(a) != set(b):
            return {'path': path, 'source_keys': sorted(a), 'replay_keys': sorted(b)}
        for key in sorted(a):
            result = first_difference(a[key], b[key], path + '/' + key)
            if result:
                return result
    elif isinstance(a, list):
        if len(a) != len(b):
            return {'path': path, 'source_length': len(a), 'replay_length': len(b)}
        for index, (left, right) in enumerate(zip(a, b)):
            result = first_difference(left, right, path + '/' + str(index))
            if result:
                return result
    elif a != b:
        return {'path': path, 'source': a, 'replay': b}
    return None


def start_sensors(world, ego):
    sensors, queues = {}, {}
    try:
        for name, spec in experiment.sensor_specs().items():
            blueprint = world.get_blueprint_library().find(spec['type'])
            for key, value in spec['attributes'].items():
                blueprint.set_attribute(key, str(value))
            pose = spec['transform']
            transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                                        carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
            sensor = world.spawn_actor(blueprint, transform, attach_to=ego)
            sensors[name], queues[name] = sensor, queue.Queue()
            sensor.listen(queues[name].put)
        return sensors, queues
    except Exception:
        for sensor in sensors.values():
            sensor.stop()
            sensor.destroy()
        raise


def step(client, world, actors, action, queues, capture_front=False):
    multi.step(client, world, actors, {'expert': action})
    frame = world.get_snapshot().frame
    front = None
    for name, items in queues.items():
        while True:
            data = items.get(timeout=60)
            if data.frame > frame:
                raise RuntimeError('{} skipped frame {}'.format(name, frame))
            if data.frame == frame:
                if name.startswith('CAM_') and (data.width, data.height) != (1600, 900):
                    raise RuntimeError('{} image dimensions differ'.format(name))
                if name == 'bev' and (data.width, data.height) != (512, 512):
                    raise RuntimeError('overhead image dimensions differ')
                if name == 'CAM_FRONT' and capture_front:
                    image = np.frombuffer(data.raw_data, dtype=np.uint8).reshape(data.height, data.width, 4)[:, :, :3]
                    ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    if not ok:
                        raise RuntimeError('front camera JPEG encoding failed')
                    front = encoded.tobytes()
                break
    boundary = reactive.boundary(world, actors, ['traffic'])
    distance = math.dist(boundary['vehicles']['expert']['location'],
                         boundary['vehicles']['traffic']['location'])
    if distance < 6.0:
        raise RuntimeError('vehicles approached within the controlled six-metre guard')
    return boundary, distance, front


def write_comparison(source, replay, path):
    if len(source) != len(replay) or not source or path.exists():
        raise ValueError('invalid source/replay frames or existing video output')
    process = subprocess.Popen(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo',
        '-pix_fmt', 'bgr24', '-s', '1600x450', '-r', '20', '-i', '-', '-c:v', 'libx264',
        '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
        '-an', str(path)], stdin=subprocess.PIPE)
    try:
        for left, right in zip(source, replay):
            frames = []
            for raw, label in ((left, 'SOURCE'), (right, 'SAME-EPISODE RESTORE')):
                image = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is None or image.shape != (900, 1600, 3):
                    raise RuntimeError('saved front camera frame is invalid')
                image = cv2.resize(image, (800, 450), interpolation=cv2.INTER_AREA)
                cv2.rectangle(image, (0, 0), (340, 26), (0, 0, 0), -1)
                cv2.putText(image, label, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
                frames.append(image)
            process.stdin.write(np.hstack(frames).tobytes())
    finally:
        process.stdin.close()
        status = process.wait()
    if status:
        raise RuntimeError('ffmpeg exited with status {}'.format(status))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--video', type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    if args.output.exists() or (args.video is not None and args.video.exists()):
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    tm, actors, sensors = None, {}, {}
    report = {'scope': 'controlled same-episode Town02 sensor-attached reactive checkpoint',
              'success': False, 'error': None, 'sensor_queues_restored': False,
              'limitations': ['not a Bench2Drive scenario or VAD rollout',
                  'sensor queues, RNG state and camera pixels are not compared or restored',
                  'native contacts and ScenarioRunner state are not captured',
                  'same-episode slots are not persistent world snapshots',
                  'caller must own ticks and all mutations']}
    try:
        print('Loading controlled Town02 scene...', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, 'Town02', args.tm_port, 0)
        weather = common.get_weather(world)
        sensors, queues = start_sensors(world, actors['expert'])
        prefix = [{'brake': 1.0} for _ in range(20)]
        distances = []
        for command in prefix:
            _, distance, _ = step(client, world, actors, command, queues)
            distances.append(distance)
        before = world.get_snapshot().frame
        try:
            reactive.prepare_running_checkpoint(client, world, tm, actors, guard, specs, 0, prefix, weather)
        except RuntimeError as exc:
            if 'sensors are outside' not in str(exc):
                raise
            report['default_guard_rejected_sensors'] = True
        else:
            raise RuntimeError('default checkpoint guard unexpectedly accepted sensors')
        recipe, slot = experiment.prepare_running_checkpoint(
            client, world, tm, actors, guard, specs, 0, prefix, weather, sensors)
        if world.get_snapshot().frame != before:
            raise RuntimeError('capture advanced the world')
        actions = [{'throttle': .35} for _ in range(12)]
        source, source_front = [], []
        print('Recording the same-control source continuation...', flush=True)
        for command in actions:
            state, distance, front = step(client, world, actors, command, queues, capture_front=args.video is not None)
            source.append(state)
            if args.video is not None:
                source_front.append(front)
            distances.append(distance)
        slot.restore()
        replay, replay_front = [], []
        print('Replaying controls after same-episode restore...', flush=True)
        for command in actions:
            state, distance, front = step(client, world, actors, command, queues, capture_front=args.video is not None)
            replay.append(state)
            if args.video is not None:
                replay_front.append(front)
            distances.append(distance)
        difference = first_difference(source, replay)
        report.update(capture_frame=before, prefix_ticks=len(prefix), continuation_ticks=len(actions),
                      sensor_names=sorted(sensors), live_sensor_count=len(sensors),
                      frames_received_per_sensor=len(prefix) + 2 * len(actions),
                      min_vehicle_center_distance_m=min(distances),
                      recipe_sensor_cameras=len(recipe['experimental_cameras']),
                      same_controls_sampled_state_exact=difference is None, first_difference=difference)
        if difference is not None:
            raise RuntimeError('sampled continuation differs after restore')
        if args.video is not None:
            write_comparison(source_front, replay_front, args.video)
            report['front_camera_comparison_video'] = str(args.video.resolve())
            report['video_scope'] = 'actual source and same-episode restored CARLA frames; JPEG intermediate'
        report['success'] = True
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            for sensor in sensors.values():
                sensor.stop()
                sensor.destroy()
            if actors:
                reactive.close(tm, actors, args.tm_port, reactive.traffic_labels(specs))
            client.get_world().apply_settings(original)
        finally:
            with args.output.open('x', encoding='utf-8') as stream:
                json.dump(report, stream, indent=2, allow_nan=False)
                stream.write('\n')
    print('Sensor-attached controlled continuation matched.', flush=True)


if __name__ == '__main__':
    main()
