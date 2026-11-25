#!/usr/bin/env python3
"""Capture and replay an experimental camera checkpoint in separate processes.

Both commands reload a dedicated CARLA world. Camera state and policy state are
not checkpointed; only one restricted camera configuration is reconstructed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'checkpoint-workspace/scripts'), str(ROOT / 'PythonAPI/examples')]
import carla
import cv2
import numpy as np
import checkpoint_fixed_props as fixed_props
import checkpoint_rolling as rolling
import checkpoint_rolling_camera_experiment as camera
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_inputs(source):
    """Verify file digests, recipe and frame numbering before server connection."""
    source = Path(source)
    manifest = json.loads((source / 'manifest.json').read_text())
    if manifest.get('schema') != 'camera-process-replay-v1':
        raise ValueError('unsupported reference manifest')
    blobs = {}
    for name in ('checkpoint.json', 'reference.json', 'camera_frames.zip', 'original.mp4'):
        data = (source / name).read_bytes()
        if digest(data) != manifest['sha256'].get(name):
            raise ValueError('reference digest mismatch: ' + name)
        blobs[name] = data
    recipe = json.loads(blobs['checkpoint.json'])
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    camera.validate_camera_config(recipe.get('experimental_camera'))
    reference = json.loads(blobs['reference.json'])
    rows = reference['frames']
    if not rows or any(row['source_frame'] != reference['checkpoint_frame'] + i + 1
                       for i, row in enumerate(rows)):
        raise ValueError('reference frames are not consecutive after the checkpoint')
    if reference['checkpoint_sha256'] != digest(blobs['checkpoint.json']):
        raise ValueError('reference belongs to a different checkpoint')
    return recipe, reference, blobs


def load_images(zip_bytes, rows):
    import io
    result = []
    with zipfile.ZipFile(io.BytesIO(zip_bytes)) as archive:
        expected = ['{:06d}.png'.format(i) for i in range(len(rows))]
        if sorted(archive.namelist()) != expected:
            raise ValueError('camera frame archive does not match the reference')
        for name in expected:
            pixels = cv2.imdecode(np.frombuffer(archive.read(name), dtype=np.uint8), cv2.IMREAD_COLOR)
            if pixels is None or pixels.shape != (360, 640, 3):
                raise ValueError('invalid reference RGB frame')
            result.append(pixels)
    return result


def capture(client, tm_port, output):
    actors, tm, sensor = {}, None, None
    report = {'operation': 'capture', 'failure': None, 'scope': 'experimental ego RGB camera and reactive TM'}
    reactive.SameEpisodeTrafficCheckpoint = camera.PassiveCameraExperiment
    try:
        world, guard, specs, actors, tm = reactive.setup(client, 'Town01', tm_port, 17)
        cfg = {'schema': 'experimental-rgb-camera-v1', 'blueprint': 'sensor.camera.rgb',
               'attachment': 'expert', 'transform': {'x': 1.5, 'y': 0.0, 'z': 1.6,
               'pitch': 0.0, 'yaw': 0.0, 'roll': 0.0}, 'image_size_x': 640,
               'image_size_y': 360, 'fov': 80, 'sensor_tick': 0.0}
        camera.validate_camera_config(cfg)
        sensor, images = camera.start_camera_from_config(world, actors, cfg)
        weather = common.get_weather(world)
        buffer = rolling.ReactivePrefixBuffer(world)
        original_prepare = reactive.prepare_running_checkpoint
        def prepare_with_camera(*args, **kwargs):
            recipe, slot = original_prepare(*args, **kwargs)
            recipe['experimental_camera'] = json.loads(json.dumps(cfg, allow_nan=False))
            return recipe, slot
        reactive.prepare_running_checkpoint = prepare_with_camera
        source, selected = [], None
        for index in range(220):
            action = {'brake': 1.0} if index < 140 else {'throttle': .4}
            observation, pixels = camera.tick_image(client, world, actors, action, images)
            snap = world.get_snapshot()
            buffer.observe_reactive(action, client, tm, actors, guard, specs, 17, weather)
            source.append({'source_frame': snap.frame, 'action': action, 'observation': observation, 'pixels': pixels})
            if index == 139:
                selected = buffer.buffer.select_and_pin(snap.frame, snap.timestamp.elapsed_seconds)
                report.update(trigger_frame=snap.frame, checkpoint_frame=selected.frame,
                              actual_before_seconds=snap.timestamp.elapsed_seconds - selected.elapsed_seconds)
        if selected is None:
            raise RuntimeError('no selected checkpoint')
        tail = [item for item in source if item['source_frame'] > selected.frame]
        if not tail or tail[0]['source_frame'] != selected.frame + 1:
            raise RuntimeError('missing checkpoint continuation')
        (output / 'checkpoint.json').write_bytes(selected.recipe_bytes)
        with zipfile.ZipFile(output / 'camera_frames.zip', 'x', compression=zipfile.ZIP_STORED) as archive:
            for index, row in enumerate(tail):
                ok, encoded = cv2.imencode('.png', row['pixels'])
                if not ok:
                    raise RuntimeError('could not encode camera image')
                archive.writestr('{:06d}.png'.format(index), encoded.tobytes())
        reference = {'checkpoint_frame': selected.frame, 'checkpoint_sha256': selected.sha256,
                     'frames': [{k: v for k, v in row.items() if k != 'pixels'} for row in tail]}
        (output / 'reference.json').write_text(json.dumps(reference, allow_nan=False))
        camera.write_video(output / 'original.mp4', [row['pixels'] for row in tail], 'ORIGINAL')
        files = ('checkpoint.json', 'reference.json', 'camera_frames.zip', 'original.mp4')
        manifest = {'schema': 'camera-process-replay-v1',
                    'sha256': {name: digest((output / name).read_bytes()) for name in files}}
        (output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        report.update(checkpoint_sha256=selected.sha256, frame_count=len(tail), camera_config=cfg)
        return report
    except BaseException as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if sensor is not None:
                sensor.stop(); sensor.destroy()
            reactive.close(tm, actors, tm_port)
        finally:
            (output / 'capture_report.json').write_text(json.dumps(report, indent=2, allow_nan=False))


def replay(client, tm_port, output, source, inputs):
    recipe, reference, blobs = inputs
    original_images = load_images(blobs['camera_frames.zip'], reference['frames'])
    actors, tm, sensor = {}, None, None
    report = {'operation': 'replay', 'failure': None, 'scope': 'experimental ego RGB camera and reactive TM',
              'sensor_internals_checkpointed': False, 'policy_state_checkpointed': False,
              'checkpoint_sha256': digest(blobs['checkpoint.json']), 'separate_process': True}
    try:
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], tm_port, recipe['tm_seed'],
                                                          recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensor, images = camera.start_camera_from_config(world, actors, recipe['experimental_camera'])
        for action in recipe['prefix']:
            camera.tick_image(client, world, actors, action, images)
        checkpoint = camera.PassiveCameraExperiment(client, world, tm, actors, guard)
        checkpoint.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        report['boundary_exact'] = True
        reconstructed = [camera.tick_image(client, world, actors, row['action'], images)
                         for row in reference['frames']]
        report['frame_count'] = len(reconstructed)
        report['first_state_difference'] = next(({'frame_offset': index + 1, **difference}
            for index, (row, (observed, _)) in enumerate(zip(reference['frames'], reconstructed))
            if (difference := camera.first_difference(row['observation'], observed)) is not None), None)
        report['exact_recorded_state_match'] = report['first_state_difference'] is None
        rgb_errors = [float(np.abs(before.astype(np.int16) - after.astype(np.int16)).mean())
                      for before, (_, after) in zip(original_images, reconstructed)]
        report['exact_rgb_frames'] = int(sum(np.array_equal(a, b) for a, (_, b) in zip(original_images, reconstructed)))
        report['rgb_mean_absolute_error_0_255'] = sum(rgb_errors) / len(rgb_errors)
        report['rgb_max_frame_mean_absolute_error_0_255'] = max(rgb_errors)
        camera.write_video(output / 'reconstructed.mp4', [image for _, image in reconstructed], 'RECONSTRUCTED')
        (output / 'original.mp4').write_bytes(blobs['original.mp4'])
        subprocess.run(['ffmpeg', '-v', 'error', '-n', '-i', str(output / 'original.mp4'),
            '-i', str(output / 'reconstructed.mp4'), '-filter_complex', 'hstack=inputs=2',
            '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p', str(output / 'side_by_side.mp4')], check=True)
        if not report['exact_recorded_state_match']:
            raise RuntimeError('recorded simulation state differs')
        return report
    except BaseException as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if sensor is not None:
                sensor.stop(); sensor.destroy()
            reactive.close(tm, actors, tm_port)
        finally:
            (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('capture', 'replay'))
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--source', help='capture output directory; required for replay')
    args = parser.parse_args()
    if (args.operation == 'replay') != (args.source is not None):
        parser.error('--source is required only for replay')
    inputs = read_inputs(args.source) if args.source else None
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    try:
        result = (capture(client, args.tm_port, output) if args.operation == 'capture' else
                  replay(client, args.tm_port, output, args.source, inputs))
        print(json.dumps(result, indent=2), flush=True)
    finally:
        client.get_world().apply_settings(original)


if __name__ == '__main__':
    main()
