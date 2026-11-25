#!/usr/bin/env python3
"""Experimental rolling checkpoint with one passive RGB camera.

This is a controlled test, not a general sensor checkpoint API. It permits one
known camera in the guard, reconstructs it before replaying the complete prefix,
and compares vehicle state and actual frame-synchronized camera output.
Use only a dedicated GPU-rendered checkpoint server: the world is reloaded.
"""
import argparse
import hashlib
import math
import json
from pathlib import Path
import queue
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'checkpoint-workspace/scripts'), str(ROOT / 'PythonAPI/examples')]
import carla
import cv2
import numpy as np
import checkpoint_fixed_props as fixed_props
import checkpoint_live_vehicles as live
import checkpoint_rolling as rolling
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive
import multi_vehicle_physics_checkpoint as multi
from checkpoint_rolling_same_control_probe import first_difference, sample
from checkpoint_tm_same_episode import SameEpisodeTrafficCheckpoint


class PassiveCameraExperiment(SameEpisodeTrafficCheckpoint):
    """Permit exactly the experiment's specified RGB sensor; no sensor state is saved."""
    camera_id = None

    def _check_world(self):
        if self.client.get_world().id != self.episode_id or self.world.id != self.episode_id:
            raise RuntimeError('world episode changed')
        live.check_settings(self.world)
        before = self.world.get_snapshot().frame
        visible = list(self.world.get_actors())
        vehicles = {a.id for a in visible if a.type_id.startswith('vehicle.')}
        if vehicles != set(self.actor_ids.values()):
            raise RuntimeError('visible vehicle set differs')
        sensors = [a for a in visible if a.type_id.startswith('sensor.')]
        if len(sensors) != 1 or sensors[0].id != self.camera_id or sensors[0].type_id != 'sensor.camera.rgb':
            raise RuntimeError('expected the one specified RGB sensor')
        if any(a.type_id.startswith(('walker.', 'controller.ai.')) for a in visible):
            raise RuntimeError('walkers remain unsupported')
        if any(self.world.get_snapshot().find(actor_id) is None for actor_id in self.actor_ids.values()):
            raise RuntimeError('checkpoint vehicle missing from snapshot')
        fixed_props.validate_current(self.world, self.guard)
        weather = common.get_weather(self.world)
        if self.weather is not None and weather != self.weather:
            raise RuntimeError('weather changed since checkpoint')
        if self.world.get_snapshot().frame != before:
            raise RuntimeError('world advanced during checkpoint preflight')
        return before, weather


def start_camera(world, transform, parent=None):
    blueprint = world.get_blueprint_library().find('sensor.camera.rgb')
    for key, value in {'image_size_x': '640', 'image_size_y': '360', 'fov': '80', 'sensor_tick': '0.0'}.items():
        blueprint.set_attribute(key, value)
    camera = (world.spawn_actor(blueprint, transform) if parent is None else
              world.spawn_actor(blueprint, transform, attach_to=parent))
    images = queue.Queue()
    camera.listen(images.put)
    PassiveCameraExperiment.camera_id = camera.id
    return camera, images



def validate_camera_config(config):
    """Validate only the two camera layouts supported by this experiment."""
    keys = {'schema', 'blueprint', 'attachment', 'transform', 'image_size_x', 'image_size_y', 'fov', 'sensor_tick'}
    if not isinstance(config, dict) or set(config) != keys:
        raise ValueError('invalid experimental camera configuration')
    if (config['schema'] != 'experimental-rgb-camera-v1' or config['blueprint'] != 'sensor.camera.rgb' or
            config['attachment'] not in (None, 'expert') or
            type(config['image_size_x']) is not int or config['image_size_x'] != 640 or
            type(config['image_size_y']) is not int or config['image_size_y'] != 360 or
            type(config['fov']) not in (int, float) or config['fov'] != 80 or
            type(config['sensor_tick']) not in (int, float) or config['sensor_tick'] != 0):
        raise ValueError('unsupported experimental camera configuration')
    pose = config['transform']
    if (not isinstance(pose, dict) or set(pose) != {'x', 'y', 'z', 'pitch', 'yaw', 'roll'} or
            any(type(value) not in (int, float) or not math.isfinite(value) for value in pose.values())):
        raise ValueError('invalid experimental camera transform')
    return config


def start_camera_from_config(world, actors, config):
    config = validate_camera_config(config)
    pose = config['transform']
    transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                                carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
    parent = actors['expert'] if config['attachment'] == 'expert' else None
    return start_camera(world, transform, parent)


def tick_image(client, world, actors, action, images):
    observation = sample(client, world, actors, action)
    frame = world.get_snapshot().frame
    while True:
        image = images.get(timeout=60)
        if image.frame > frame:
            raise RuntimeError('camera skipped expected frame {}'.format(frame))
        if image.frame == frame:
            pixels = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(360, 640, 4)[:, :, :3].copy()
            return observation, pixels


def write_video(path, images, title):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), 20, (640, 360))
    if not writer.isOpened():
        raise RuntimeError('cannot create video')
    try:
        for index, pixels in enumerate(images):
            frame = pixels.copy()
            cv2.rectangle(frame, (0, 0), (640, 54), (0, 0, 0), -1)
            cv2.putText(frame, title + ' - LIVE CARLA CAMERA', (12, 22), cv2.FONT_HERSHEY_SIMPLEX, .55, (255,255,255), 1)
            cv2.putText(frame, 'frame {} / {}'.format(index + 1, len(images)), (12, 46), cv2.FONT_HERSHEY_SIMPLEX, .5, (255,255,255), 1)
            writer.write(frame)
    finally:
        writer.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--camera-view', choices=('overhead', 'ego-front'), default='overhead')
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    actors, tm, camera = {}, None, None
    report = {'scope': 'experimental controlled Town01; one passive RGB camera, ego and reactive TM vehicle',
              'failure': None, 'sensor_state_checkpointed': False, 'camera_view': args.camera_view}
    # This substitution is local to the experiment process only.
    reactive.SameEpisodeTrafficCheckpoint = PassiveCameraExperiment
    try:
        world, guard, specs, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
        point_a = carla.Location(**{axis: specs[0]['transform'][axis] for axis in ('x', 'y', 'z')})
        point_b = world.get_map().get_spawn_points()[specs[1]['spawn_index']].location
        transform = carla.Transform(carla.Location(x=(point_a.x + point_b.x) / 2,
                                                    y=(point_a.y + point_b.y) / 2 + 4, z=40),
                                    carla.Rotation(pitch=-90))
        if args.camera_view == 'ego-front':
            transform = carla.Transform(carla.Location(x=1.5, z=1.6))
        report['camera'] = {'schema': 'experimental-rgb-camera-v1', 'blueprint': 'sensor.camera.rgb', 'attachment': 'expert' if args.camera_view == 'ego-front' else None,
            'transform': {'x': transform.location.x, 'y': transform.location.y, 'z': transform.location.z,
                          'pitch': transform.rotation.pitch, 'yaw': transform.rotation.yaw, 'roll': transform.rotation.roll},
            'image_size_x': 640, 'image_size_y': 360, 'fov': 80, 'sensor_tick': 0.0}
        validate_camera_config(report['camera'])
        camera, images = start_camera_from_config(world, actors, report['camera'])
        weather = common.get_weather(world)
        original_prepare = reactive.prepare_running_checkpoint
        # This wrapper affects only this experiment, leaving the production
        # recipe and sensor guards unchanged.
        def prepare_with_camera(*prepare_args, **prepare_kwargs):
            recipe, slot = original_prepare(*prepare_args, **prepare_kwargs)
            recipe['experimental_camera'] = json.loads(json.dumps(report['camera'], allow_nan=False))
            return recipe, slot
        reactive.prepare_running_checkpoint = prepare_with_camera
        buffer = rolling.ReactivePrefixBuffer(world)
        source, chosen = [], None
        for index in range(220):
            action = {'brake': 1.0} if index < 140 else {'throttle': .4}
            observation, pixels = tick_image(client, world, actors, action, images)
            snap = world.get_snapshot()
            buffer.observe_reactive(action, client, tm, actors, guard, specs, 17, weather)
            source.append({'frame': snap.frame, 'action': action, 'observation': observation, 'image': pixels})
            if index == 139:
                chosen = buffer.buffer.select_and_pin(snap.frame, snap.timestamp.elapsed_seconds)
                report.update(trigger_frame=snap.frame, checkpoint_frame=chosen.frame,
                              actual_before_seconds=snap.timestamp.elapsed_seconds - chosen.elapsed_seconds,
                              checkpoint_sha256=chosen.sha256)
        if chosen is None:
            raise RuntimeError('no checkpoint selected')
        tail = [row for row in source if row['frame'] > chosen.frame]
        if not tail or tail[0]['frame'] != chosen.frame + 1:
            raise RuntimeError('missing source continuation')
        recipe = chosen.recipe()
        with (output / 'checkpoint.json').open('xb') as handle:
            handle.write(chosen.recipe_bytes)
        saved_bytes = (output / 'checkpoint.json').read_bytes()
        if hashlib.sha256(saved_bytes).hexdigest() != chosen.sha256:
            raise RuntimeError('saved checkpoint digest differs from selected recipe')
        recipe = json.loads(saved_bytes)
        reactive.validate_recipe(recipe, allow_experimental_camera=True)
        validate_camera_config(recipe.get('experimental_camera'))
        report['camera_config_reloaded_from_artifact'] = True
        camera.stop(); camera.destroy(); camera = None
        reactive.close(tm, actors, args.tm_port)
        actors, tm = {}, None
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port,
            recipe['tm_seed'], recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        camera, images = start_camera_from_config(world, actors, recipe['experimental_camera'])
        for action in recipe['prefix']:
            tick_image(client, world, actors, action, images)
        checkpoint = PassiveCameraExperiment(client, world, tm, actors, guard)
        checkpoint.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        report['boundary_exact'] = True
        reconstructed = [tick_image(client, world, actors, row['action'], images) for row in tail]
        report['frame_count'] = len(tail)
        report['first_state_difference'] = next(({'frame_offset': i + 1, **difference}
            for i, (row, (observation, _)) in enumerate(zip(tail, reconstructed))
            if (difference := first_difference(row['observation'], observation)) is not None), None)
        report['exact_recorded_state_match'] = report['first_state_difference'] is None
        source_hashes = [hashlib.sha256(row['image'].tobytes()).hexdigest() for row in tail]
        replay_hashes = [hashlib.sha256(image.tobytes()).hexdigest() for _, image in reconstructed]
        report['exact_rgb_frames'] = sum(a == b for a, b in zip(source_hashes, replay_hashes))
        report['camera_frame_count'] = len(source_hashes)
        rgb_errors = [float(np.abs(row['image'].astype(np.int16) - image.astype(np.int16)).mean())
                      for row, (_, image) in zip(tail, reconstructed)]
        report['rgb_mean_absolute_error_0_255'] = sum(rgb_errors) / len(rgb_errors)
        report['rgb_max_frame_mean_absolute_error_0_255'] = max(rgb_errors)
        report['rgb_hashes'] = {'source': source_hashes, 'reconstructed': replay_hashes}
        write_video(output / 'original.mp4', [row['image'] for row in tail], 'ORIGINAL')
        write_video(output / 'reconstructed.mp4', [image for _, image in reconstructed], 'RECONSTRUCTED')
        subprocess.run(['ffmpeg', '-v', 'error', '-n', '-i', str(output / 'original.mp4'),
            '-i', str(output / 'reconstructed.mp4'), '-filter_complex', 'hstack=inputs=2',
            '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p', str(output / 'side_by_side.mp4')], check=True)
        print(json.dumps({key: value for key, value in report.items() if key != 'rgb_hashes'}, indent=2), flush=True)
        if not report['exact_recorded_state_match']:
            raise RuntimeError('recorded simulation state differs')
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        if camera is not None:
            camera.stop(); camera.destroy()
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(original)
        common.atomic_create(output / 'report.json', report)


if __name__ == '__main__':
    main()
