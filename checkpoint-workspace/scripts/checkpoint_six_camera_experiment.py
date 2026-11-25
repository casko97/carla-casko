"""Restricted full-resolution VAD camera rig, for controlled probes only."""
import copy
import json
import queue

import carla
import numpy as np
import checkpoint_multicamera_experiment as multi
from checkpoint_rolling_same_control_probe import sample


def camera_configs():
    entries = [('CAM_FRONT', .8, 0., 0., 70), ('CAM_FRONT_LEFT', .27, -.55, -55., 70),
               ('CAM_FRONT_RIGHT', .27, .55, 55., 70), ('CAM_BACK', -2., 0., 180., 110),
               ('CAM_BACK_LEFT', -.32, -.55, -110., 70), ('CAM_BACK_RIGHT', -.32, .55, 110., 70)]
    return [{'id': name, 'blueprint': 'sensor.camera.rgb', 'attachment': 'expert',
             'transform': {'x': x, 'y': y, 'z': 1.6, 'roll': 0., 'pitch': 0., 'yaw': yaw},
             'image_size_x': 1600, 'image_size_y': 900, 'fov': fov, 'sensor_tick': 0.}
            for name, x, y, yaw, fov in entries]


def validate_camera_configs(configs):
    try:
        valid = json.dumps(configs, sort_keys=True, allow_nan=False) == json.dumps(camera_configs(), sort_keys=True)
    except (TypeError, ValueError):
        valid = False
    if not valid:
        raise ValueError('unsupported experimental six-camera configuration')
    return copy.deepcopy(configs)


def start_cameras(world, actors, configs):
    configs = validate_camera_configs(configs)
    sensors, queues = {}, {}
    try:
        for spec in configs:
            blueprint = world.get_blueprint_library().find(spec['blueprint'])
            for key in ('image_size_x', 'image_size_y', 'fov', 'sensor_tick'):
                blueprint.set_attribute(key, str(spec[key]))
            pose = spec['transform']
            transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
            sensor = world.spawn_actor(blueprint, transform, attach_to=actors[spec['attachment']])
            sensors[spec['id']] = sensor
            queues[spec['id']] = queue.Queue()
            sensor.listen(queues[spec['id']].put)
        return sensors, queues
    except Exception:
        multi.stop_cameras(sensors)
        raise


def step(client, world, actors, action, queues):
    observation = sample(client, world, actors, action)
    frame = world.get_snapshot().frame
    result = {}
    for name, images in queues.items():
        while True:
            image = images.get(timeout=60)
            if image.frame > frame:
                raise RuntimeError('{} skipped frame {}'.format(name, frame))
            if image.frame == frame:
                if image.width != 1600 or image.height != 900:
                    raise RuntimeError('{} dimensions differ'.format(name))
                result[name] = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(900, 1600, 4)[:, :, :3].copy()
                break
    return observation, result
