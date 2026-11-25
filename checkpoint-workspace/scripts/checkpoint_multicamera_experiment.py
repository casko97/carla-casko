"""Restricted two-camera test support; not a general sensor checkpoint API."""
import copy
import json
import queue

import carla
import numpy as np
import checkpoint_fixed_props as fixed_props
import checkpoint_live_vehicles as live
import checkpoint_scenario_bundle as common
from checkpoint_rolling_same_control_probe import sample
from checkpoint_tm_same_episode import SameEpisodeTrafficCheckpoint


def camera_configs():
    """Use two VAD mounting angles at reduced resolution for the controlled test."""
    specs = [('CAM_FRONT', .8, 0., 0.), ('CAM_FRONT_LEFT', .27, -.55, -55.)]
    return [{'id': name, 'blueprint': 'sensor.camera.rgb', 'attachment': 'expert',
             'transform': {'x': x, 'y': y, 'z': 1.6, 'roll': 0., 'pitch': 0., 'yaw': yaw},
             'image_size_x': 640, 'image_size_y': 360, 'fov': 70, 'sensor_tick': 0.}
            for name, x, y, yaw in specs]


def validate_camera_configs(configs):
    """Fail closed for anything other than the two explicitly tested cameras."""
    try:
        valid = json.dumps(configs, sort_keys=True, allow_nan=False) == json.dumps(camera_configs(), sort_keys=True)
    except (TypeError, ValueError):
        valid = False
    if not valid:
        raise ValueError('unsupported experimental multi-camera configuration')
    return copy.deepcopy(configs)


class MultiCameraCheckpoint(SameEpisodeTrafficCheckpoint):
    """Experiment-only guard permitting exactly the declared RGB actors."""
    camera_ids = None

    def _check_world(self):
        if self.client.get_world().id != self.episode_id or self.world.id != self.episode_id:
            raise RuntimeError('world episode changed')
        live.check_settings(self.world)
        frame = self.world.get_snapshot().frame
        visible = list(self.world.get_actors())
        vehicles = {a.id for a in visible if a.type_id.startswith('vehicle.')}
        if vehicles != set(self.actor_ids.values()):
            raise RuntimeError('visible vehicle set differs')
        sensors = [a for a in visible if a.type_id.startswith('sensor.')]
        if (self.camera_ids is None or len(sensors) != len(self.camera_ids) or
                {a.id for a in sensors} != set(self.camera_ids) or
                any(a.type_id != 'sensor.camera.rgb' for a in sensors)):
            raise RuntimeError('visible sensors differ from the declared RGB cameras')
        if any(a.type_id.startswith(('walker.', 'controller.ai.')) for a in visible):
            raise RuntimeError('walkers remain unsupported')
        if any(self.world.get_snapshot().find(actor_id) is None for actor_id in self.actor_ids.values()):
            raise RuntimeError('checkpoint vehicle missing from snapshot')
        fixed_props.validate_current(self.world, self.guard)
        weather = common.get_weather(self.world)
        if self.weather is not None and weather != self.weather:
            raise RuntimeError('weather changed since checkpoint')
        if self.world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during checkpoint preflight')
        return frame, weather


def start_cameras(world, actors, configs):
    configs = validate_camera_configs(configs)
    sensors, queues = {}, {}
    try:
        for spec in configs:
            bp = world.get_blueprint_library().find(spec['blueprint'])
            for key in ('image_size_x', 'image_size_y', 'fov', 'sensor_tick'):
                bp.set_attribute(key, str(spec[key]))
            pose = spec['transform']
            transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
            sensor = world.spawn_actor(bp, transform, attach_to=actors[spec['attachment']])
            sensors[spec['id']] = sensor
            queues[spec['id']] = queue.Queue()
            sensor.listen(queues[spec['id']].put)
        MultiCameraCheckpoint.camera_ids = {sensor.id for sensor in sensors.values()}
        return sensors, queues
    except Exception:
        stop_cameras(sensors)
        raise


def stop_cameras(sensors):
    for sensor in sensors.values():
        sensor.stop()
        sensor.destroy()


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
                result[name] = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(360, 640, 4)[:, :, :3].copy()
                break
    return observation, result
