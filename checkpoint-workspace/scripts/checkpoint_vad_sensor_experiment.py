"""Guarded sensor-attached reactive checkpoint experiment.

This is limited to the controlled fixed-prop two-controller workflow. It
does not capture sensor queues, simulator contacts or ScenarioRunner state.
"""
import copy
import json
import math

import carla
import numpy as np
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive
import checkpoint_navigation_experiment as navigation
import checkpoint_six_camera_experiment as six


def camera_configs():
    """The six VAD cameras plus the separate overhead RGB camera."""
    return six.camera_configs() + [{'id': 'bev', 'blueprint': 'sensor.camera.rgb',
        'attachment': 'expert', 'transform': {'x': 0., 'y': 0., 'z': 50.,
        'roll': 0., 'pitch': -90., 'yaw': 0.}, 'image_size_x': 512,
        'image_size_y': 512, 'fov': 50, 'sensor_tick': 0.}]


def sensor_specs():
    config = navigation.navigation_config()
    specs = {}
    for camera in camera_configs():
        specs[camera['id']] = {'type': camera['blueprint'], 'transform': camera['transform'],
            'attributes': {key: camera[key] for key in ('image_size_x', 'image_size_y', 'fov', 'sensor_tick')}}
    for name, key in (('GPS', 'gnss'), ('IMU', 'imu')):
        specs[name] = {'type': config[key]['blueprint'], 'transform': config['transform'],
                       'attributes': config[key]['attributes']}
    return copy.deepcopy(specs)


def _expected_matrix(pose):
    transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
        carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
    return np.asarray(transform.get_matrix(), dtype=np.float64)


def validate_sensor_suite(ego, sensors):
    """Check the declared live suite, attributes, parent and relative pose."""
    specs = sensor_specs()
    if not isinstance(sensors, dict) or set(sensors) != set(specs):
        raise ValueError('sensor suite must contain the declared seven cameras, GNSS and IMU')
    ids = [sensor.id for sensor in sensors.values()]
    if len(set(ids)) != len(ids):
        raise ValueError('sensor actors must have unique IDs')
    inverse = np.asarray(ego.get_transform().get_inverse_matrix(), dtype=np.float64)
    for name, spec in specs.items():
        sensor = sensors[name]
        if sensor.type_id != spec['type'] or sensor.parent is None or sensor.parent.id != ego.id:
            raise ValueError('{} has an unexpected type or parent'.format(name))
        for key, expected in spec['attributes'].items():
            try:
                actual = float(sensor.attributes[key])
                expected = float(expected)
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError('{} missing numeric sensor attribute {}'.format(name, key)) from exc
            if not math.isfinite(actual) or not math.isclose(actual, expected, rel_tol=1e-6, abs_tol=1e-7):
                raise ValueError('{} sensor attribute {} differs'.format(name, key))
        actual_matrix = inverse @ np.asarray(sensor.get_transform().get_matrix(), dtype=np.float64)
        if not np.allclose(actual_matrix, _expected_matrix(spec['transform']), rtol=0., atol=1e-3):
            raise ValueError('{} sensor mount differs'.format(name))


class VADSensorCheckpoint(navigation.NavigationCheckpoint):
    """Same-episode guard for an explicit, per-instance live sensor suite."""
    def __init__(self, client, world, traffic_manager, actors, fixed_props_guard, sensors):
        if 'expert' not in actors:
            raise ValueError('sensor suite requires the expert vehicle')
        validate_sensor_suite(actors['expert'], sensors)
        super().__init__(client, world, traffic_manager, actors, fixed_props_guard)
        self.sensors = dict(sensors)
        self.sensor_types = {sensor.id: sensor.type_id for sensor in sensors.values()}

    def _check_world(self):
        frame, weather = super()._check_world()
        validate_sensor_suite(self.actors['expert'], self.sensors)
        if self.world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced while validating sensors')
        return frame, weather


def prepare_running_checkpoint(client, world, tm, actors, guard, specs, seed, prefix,
                               initial_weather, sensors, tm_config=None):
    """Capture a controlled boundary without changing the default sensor guard."""
    validate_sensor_suite(actors['expert'], sensors)
    def factory(client, world, tm, actors, guard):
        return VADSensorCheckpoint(client, world, tm, actors, guard, sensors)
    recipe, slot = reactive._prepare_running_checkpoint(
        client, world, tm, actors, guard, copy.deepcopy(specs), seed, copy.deepcopy(prefix),
        copy.deepcopy(initial_weather), copy.deepcopy(tm_config), factory)
    recipe['experimental_cameras'] = camera_configs()
    recipe['experimental_navigation'] = navigation.navigation_config()
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    return recipe, slot


def validate_recipe(recipe):
    """Accept only this explicitly declared experimental sensor configuration."""
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    experimental_keys = {key for key in recipe if key.startswith('experimental_')}
    if experimental_keys != {'experimental_cameras', 'experimental_navigation'}:
        raise ValueError('unexpected experimental sensor recipe fields')
    try:
        actual = json.dumps(recipe['experimental_cameras'], sort_keys=True, allow_nan=False)
        expected = json.dumps(camera_configs(), sort_keys=True, allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ValueError('invalid experimental camera configuration') from exc
    if actual != expected:
        raise ValueError('unsupported experimental VAD camera configuration')
    navigation.validate_navigation_config(recipe['experimental_navigation'])
    return recipe


def reconstruct(client, recipe, tm_port, *, start_sensors, replay_tick, close_sensors):
    """Rebuild a controlled recipe in a fresh episode using caller-owned callbacks.

    This reloads the target world. Call only on a dedicated server. The
    callbacks must create/drain the declared suite, advance exactly one tick
    per recorded control, and clean up their sensors. The caller owns the
    returned session and must stop/destroy its sensors and TM vehicles.
    Sensor internals, arbitrary world state and ScenarioRunner are not restored.
    """
    try:
        recipe = json.loads(json.dumps(recipe, sort_keys=True, allow_nan=False))
    except (TypeError, ValueError) as exc:
        raise ValueError('recipe must be finite JSON data') from exc
    validate_recipe(recipe)
    if not all(callable(fn) for fn in (start_sensors, replay_tick, close_sensors)):
        raise ValueError('sensor and tick callbacks must be callable')
    actors, sensors, tm, specs = {}, {}, None, None
    try:
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], tm_port,
            recipe['tm_seed'], recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed map props differ')
        sensors, sensor_context = start_sensors(world, actors['expert'])
        episode = world.id
        for action in recipe['prefix']:
            frame = world.get_snapshot().frame
            replay_tick(client, world, actors, action, sensor_context)
            if world.id != episode or world.get_snapshot().frame != frame + 1:
                raise RuntimeError('prefix callback did not advance exactly one frame')
        slot = VADSensorCheckpoint(client, world, tm, actors, guard, sensors)
        frame = slot.capture()
        observed = reactive.boundary(world, actors, reactive.traffic_labels(specs))
        if world.get_snapshot().frame != frame or observed != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        if common.fingerprint(recipe['map']) != recipe['identity']:
            raise RuntimeError('selected artifacts changed during reconstruction')
        return world, actors, tm, sensors, sensor_context, slot
    except Exception:
        try:
            if sensors:
                close_sensors(sensors)
        finally:
            if actors:
                reactive.close(tm, actors, tm_port, reactive.traffic_labels(specs))
        raise
