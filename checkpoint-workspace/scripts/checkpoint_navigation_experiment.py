"""Experimental two-camera, GNSS, IMU and speed checkpoint test support."""
import copy
import json
import math
import queue

import carla
import checkpoint_fixed_props as fixed_props
import checkpoint_live_vehicles as live
import checkpoint_multicamera_experiment as multi
import checkpoint_scenario_bundle as common
from checkpoint_tm_same_episode import SameEpisodeTrafficCheckpoint


def navigation_config():
    """Match the local leaderboard sensor wrapper and deterministic seed patch."""
    return {'schema': 'experimental-navigation-v1', 'attachment': 'expert',
            'transform': {'x': -1.4, 'y': 0., 'z': 0., 'roll': 0., 'pitch': 0., 'yaw': 0.},
            'gnss': {'blueprint': 'sensor.other.gnss', 'attributes': {
                'noise_alt_stddev': '0.000005', 'noise_lat_stddev': '0.000005',
                'noise_lon_stddev': '0.000005', 'noise_alt_bias': '0.0', 'noise_lat_bias': '0.0',
                'noise_lon_bias': '0.0', 'noise_seed': '0', 'sensor_tick': '0.0'}},
            'imu': {'blueprint': 'sensor.other.imu', 'attributes': {
                'noise_accel_stddev_x': '0.001', 'noise_accel_stddev_y': '0.001',
                'noise_accel_stddev_z': '0.015', 'noise_gyro_stddev_x': '0.001',
                'noise_gyro_stddev_y': '0.001', 'noise_gyro_stddev_z': '0.001',
                'noise_seed': '1', 'sensor_tick': '0.0'}},
            'speed': {'method': 'leaderboard_forward_velocity_projection', 'frequency_hz': 20}}


def validate_navigation_config(config):
    try:
        valid = json.dumps(config, sort_keys=True, allow_nan=False) == json.dumps(navigation_config(), sort_keys=True)
    except (TypeError, ValueError):
        valid = False
    if not valid:
        raise ValueError('unsupported experimental navigation configuration')
    return copy.deepcopy(config)


class NavigationCheckpoint(SameEpisodeTrafficCheckpoint):
    """Experiment-only guard for the declared RGB cameras, IMU and GNSS."""
    sensor_types = None

    def _check_world(self):
        if self.client.get_world().id != self.episode_id or self.world.id != self.episode_id:
            raise RuntimeError('world episode changed')
        live.check_settings(self.world)
        frame = self.world.get_snapshot().frame
        visible = list(self.world.get_actors())
        if {a.id for a in visible if a.type_id.startswith('vehicle.')} != set(self.actor_ids.values()):
            raise RuntimeError('visible vehicle set differs')
        sensors = {a.id: a.type_id for a in visible if a.type_id.startswith('sensor.')}
        if self.sensor_types is None or sensors != self.sensor_types:
            raise RuntimeError('visible sensors differ from the declared sensor suite')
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


def start_sensors(world, actors, camera_configs, nav_config, camera_backend=multi):
    nav_config = validate_navigation_config(nav_config)
    cameras, camera_queues = camera_backend.start_cameras(world, actors, camera_configs)
    sensors, nav_queues = dict(cameras), {}
    try:
        pose = nav_config['transform']
        transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
            carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
        for key, label in (('gnss', 'GPS'), ('imu', 'IMU')):
            spec = nav_config[key]
            blueprint = world.get_blueprint_library().find(spec['blueprint'])
            for name, value in spec['attributes'].items():
                blueprint.set_attribute(name, value)
            sensor = world.spawn_actor(blueprint, transform, attach_to=actors['expert'])
            sensors[label] = sensor
            nav_queues[label] = queue.Queue()
            sensor.listen(nav_queues[label].put)
        NavigationCheckpoint.sensor_types = {sensor.id: sensor.type_id for sensor in sensors.values()}
        return sensors, camera_queues, nav_queues
    except Exception:
        multi.stop_cameras(sensors)
        raise


def _for_frame(images, frame, name):
    while True:
        data = images.get(timeout=60)
        if data.frame > frame:
            raise RuntimeError('{} skipped frame {}'.format(name, frame))
        if data.frame == frame:
            return data


def forward_speed(actor):
    """Same forward projection as leaderboard SpeedometerReader."""
    velocity = actor.get_velocity()
    rotation = actor.get_transform().rotation
    pitch, yaw = math.radians(rotation.pitch), math.radians(rotation.yaw)
    return (velocity.x * math.cos(pitch) * math.cos(yaw) +
            velocity.y * math.cos(pitch) * math.sin(yaw) + velocity.z * math.sin(pitch))


def step(client, world, actors, action, camera_queues, nav_queues, camera_backend=multi):
    observed, images = camera_backend.step(client, world, actors, action, camera_queues)
    frame = world.get_snapshot().frame
    gps = _for_frame(nav_queues['GPS'], frame, 'GPS')
    imu = _for_frame(nav_queues['IMU'], frame, 'IMU')
    values = {'GPS': [gps.latitude, gps.longitude, gps.altitude],
              'IMU': [imu.accelerometer.x, imu.accelerometer.y, imu.accelerometer.z,
                      imu.gyroscope.x, imu.gyroscope.y, imu.gyroscope.z, imu.compass],
              'SPEED': [forward_speed(actors['expert'])]}
    if any(not math.isfinite(value) for row in values.values() for value in row):
        raise RuntimeError('non-finite navigation sensor value')
    return observed, images, values
