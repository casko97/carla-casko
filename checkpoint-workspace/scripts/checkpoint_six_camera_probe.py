#!/usr/bin/env python3
"""Capture and reconstruct a controlled six-camera checkpoint; not Bench2Drive."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'checkpoint-workspace/scripts'), str(ROOT / 'PythonAPI/examples')]
import carla
import cv2
import numpy as np
import checkpoint_fixed_props as fixed
import checkpoint_multicamera_experiment as multi
import checkpoint_navigation_experiment as nav
import checkpoint_rolling_camera_experiment as camera
import checkpoint_scenario_bundle as common
import checkpoint_six_camera_experiment as six
import checkpoint_tm_prefix_reconstruction as reactive


def save_frame(output, index, observed, pixels, values):
    frame = {'state': observed, 'navigation': values}
    for name, image in pixels.items():
        path = output / ('{:03d}_{}.png'.format(index, name))
        if not cv2.imwrite(str(path), image):
            raise RuntimeError('unable to save camera image')
    return frame


def run(args):
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm = {}, {}, None
    try:
        if args.operation == 'capture':
            world, guard, specs, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
            configs, nav_config = six.camera_configs(), nav.navigation_config()
            sensors, queues, nav_queues = nav.start_sensors(world, actors, configs, nav_config, six)
            weather = common.get_weather(world)
            prefix = [{'brake': 1.0} for _ in range(8)]
            for action in prefix:
                observed, pixels, values = nav.step(client, world, actors, action, queues, nav_queues, six)
            reactive.SameEpisodeTrafficCheckpoint = nav.NavigationCheckpoint
            recipe, _slot = reactive.prepare_running_checkpoint(client, world, tm, actors, guard, specs, 17, prefix, weather)
            recipe['experimental_cameras'], recipe['experimental_navigation'] = configs, nav_config
            continuation = [{'throttle': .4} for _ in range(3)]
            (output / 'recipe.json').write_text(json.dumps(recipe, indent=2, allow_nan=False))
            rows = [save_frame(output, 0, observed, pixels, values)]
            for action in continuation:
                observed, pixels, values = nav.step(client, world, actors, action, queues, nav_queues, six)
                rows.append(save_frame(output, len(rows), observed, pixels, values))
            (output / 'source.json').write_text(json.dumps({'continuation': continuation, 'frames': rows}, allow_nan=False))
            return {'scope': 'controlled scripted Town01, six VAD cameras; no VAD or ScenarioRunner',
                    'frames': len(rows), 'camera_names': [item['id'] for item in configs]}
        source_dir = Path(args.source)
        recipe = json.loads((source_dir / 'recipe.json').read_text())
        source = json.loads((source_dir / 'source.json').read_text())
        reactive.validate_recipe(recipe, allow_experimental_camera=True)
        six.validate_camera_configs(recipe['experimental_cameras'])
        nav.validate_navigation_config(recipe['experimental_navigation'])
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensors, queues, nav_queues = nav.start_sensors(world, actors, recipe['experimental_cameras'],
                                                        recipe['experimental_navigation'], six)
        for action in recipe['prefix']:
            observed, pixels, values = nav.step(client, world, actors, action, queues, nav_queues, six)
        slot = nav.NavigationCheckpoint(client, world, tm, actors, guard)
        slot.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('checkpoint boundary differs')
        images = {s['id']: [] for s in recipe['experimental_cameras']}
        errors = []
        for index in range(len(source['frames'])):
            if index:
                observed, pixels, values = nav.step(client, world, actors, source['continuation'][index-1], queues, nav_queues, six)
            save_frame(output, index, observed, pixels, values)
            source_frame = source['frames'][index]
            errors.append({'state': camera.first_difference(source_frame['state'], observed),
                           'navigation_exact': source_frame['navigation'] == values})
            for name, image in pixels.items():
                reference = cv2.imread(str(source_dir / ('{:03d}_{}.png'.format(index, name))), cv2.IMREAD_COLOR)
                if reference is None or reference.shape != image.shape:
                    raise RuntimeError('missing or malformed source image')
                images[name].append(float(np.abs(reference.astype(np.int16) - image.astype(np.int16)).mean()))
        result = {'scope': 'controlled scripted Town01, six VAD cameras; no VAD or ScenarioRunner',
                  'boundary_exact': True, 'frames': len(errors), 'frame_results': errors,
                  'camera_mean_absolute_error_0_255': images,
                  'limitations': ['fresh world prefix reconstruction, not native sensor snapshot',
                                  'no policy or ScenarioRunner state', 'RGB equality not required']}
        if any(item['state'] is not None or not item['navigation_exact'] for item in errors):
            raise RuntimeError('state or navigation observations differ: {}'.format(errors))
        return result
    finally:
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('capture', 'replay'))
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--source')
    args = parser.parse_args()
    if args.operation == 'replay' and not args.source:
        parser.error('replay requires --source')
    result = run(args)
    (Path(args.output) / 'report.json').write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
