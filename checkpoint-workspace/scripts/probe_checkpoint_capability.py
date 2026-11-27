#!/usr/bin/env python3
"""Create a disposable Town02 scene and exercise the read-only preflight.

This probe reloads the world and spawns/destroys actors. Use only a dedicated
server. The inspected interface itself is read-only.
"""
import argparse
import json
from pathlib import Path
import carla
from checkpoint_capability import inspect_checkpoint_capability

CAMERAS = [
    ('CAM_FRONT', .8, 0, 1.6, 0, 0, 1600, 900, 70),
    ('CAM_FRONT_LEFT', .27, -.55, 1.6, 0, -55, 1600, 900, 70),
    ('CAM_FRONT_RIGHT', .27, .55, 1.6, 0, 55, 1600, 900, 70),
    ('CAM_BACK', -2, 0, 1.6, 0, 180, 1600, 900, 110),
    ('CAM_BACK_LEFT', -.32, -.55, 1.6, 0, -110, 1600, 900, 70),
    ('CAM_BACK_RIGHT', -.32, .55, 1.6, 0, 110, 1600, 900, 70),
    ('bev', 0, 0, 50, -90, 0, 512, 512, 50),
]


def create_sensor(world, parent, type_id, label, transform, attributes):
    blueprint = world.get_blueprint_library().find(type_id)
    if blueprint.has_attribute('role_name'):
        blueprint.set_attribute('role_name', label)
    for name, value in attributes.items():
        blueprint.set_attribute(name, str(value))
    return world.spawn_actor(blueprint, transform, attach_to=parent)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(180)
    print('Connecting to the dedicated server...', flush=True)
    world = client.get_world()
    print('Enabling synchronous settings and loading Town02...', flush=True)
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = .05
    settings.substepping = True
    settings.max_substep_delta_time = .01
    settings.max_substeps = 10
    settings.deterministic_ragdolls = True
    world.apply_settings(settings)
    world = client.load_world('Town02', reset_settings=False)
    print('Setting up vehicles and sensors...', flush=True)
    tm = client.get_trafficmanager(args.tm_port)
    tm.set_synchronous_mode(True)
    tm.set_random_device_seed(0)
    actors = []
    try:
        library = world.get_blueprint_library()
        for role, point in zip(('hero', 'background'), world.get_map().get_spawn_points()[:2]):
            blueprint = library.find('vehicle.audi.tt')
            blueprint.set_attribute('role_name', role)
            actor = world.try_spawn_actor(blueprint, point)
            if actor is None:
                raise RuntimeError('could not spawn {}'.format(role))
            actors.append(actor)
        actors[1].set_autopilot(True, args.tm_port)
        world.tick()
        without_sensors = inspect_checkpoint_capability(world)
        for label, x, y, z, pitch, yaw, width, height, fov in CAMERAS:
            transform = carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw))
            actors.append(create_sensor(world, actors[0], 'sensor.camera.rgb', label, transform,
                                       {'image_size_x': width, 'image_size_y': height, 'fov': fov}))
        for label, type_id, tick in [('IMU', 'sensor.other.imu', .05), ('GPS', 'sensor.other.gnss', .01)]:
            transform = carla.Transform(carla.Location(x=-1.4), carla.Rotation())
            actors.append(create_sensor(world, actors[0], type_id, label, transform, {'sensor_tick': tick}))
        # CARLA's actor list is updated on a simulation tick after spawning.
        world.tick()
        print('Inspecting the assembled scene...', flush=True)
        before_frame = world.get_snapshot().frame
        before_ids = sorted(actor.id for actor in world.get_actors())
        before_settings = world.get_settings()
        with_sensors = inspect_checkpoint_capability(world)
        after_frame = world.get_snapshot().frame
        after_ids = sorted(actor.id for actor in world.get_actors())
        after_settings = world.get_settings()
        checks = {'same_frame': before_frame == after_frame == with_sensors['start_frame'] == with_sensors['end_frame'],
                  'same_actor_ids': before_ids == after_ids,
                  'same_sync': before_settings.synchronous_mode == after_settings.synchronous_mode,
                  'same_fixed_delta': before_settings.fixed_delta_seconds == after_settings.fixed_delta_seconds,
                  'two_vehicles': with_sensors['actor_counts'].get('vehicle') == 2,
                  'nine_carla_sensors': with_sensors['actor_counts'].get('sensor') == 9,
                  'unsupported_sensors': 'sensors_outside_reactive_workflow' in with_sensors['unsupported_reasons'],
                  'sensor_free_not_certified': without_sensors['status'] == 'unknown'}
        report = {'scope': 'controlled Town02 scene; synthetic setup, no VAD rollout or restore',
                  'checks': checks, 'without_sensors': without_sensors, 'with_sensors': with_sensors,
                  'notes': ['The speedometer is a benchmark pseudo sensor, not a CARLA actor.',
                            'The probe did not listen to camera streams or test image output.',
                            'Same-frame checks do not prove absence of within-frame mutations.']}
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
        if not all(checks.values()):
            raise RuntimeError('one or more capability probe checks failed')
        print('All {} capability probe checks passed.'.format(len(checks)))
    finally:
        if len(actors) > 1:
            actors[1].set_autopilot(False, args.tm_port)
        for actor in reversed(actors):
            actor.destroy()
        tm.set_synchronous_mode(False)
        settings = world.get_settings()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)


if __name__ == '__main__':
    main()
