from types import SimpleNamespace

from checkpoint_capability import inspect_checkpoint_capability


class World:
    def __init__(self, actors=(), frames=(10, 10), sync=True):
        self.actors = actors
        self.frames = iter(frames)
        self.settings = SimpleNamespace(synchronous_mode=sync, fixed_delta_seconds=.05,
                                        substepping=True, max_substep_delta_time=.01,
                                        max_substeps=10, deterministic_ragdolls=True)
        self.calls = []

    def get_snapshot(self):
        self.calls.append('get_snapshot')
        return SimpleNamespace(frame=next(self.frames))

    def get_settings(self):
        self.calls.append('get_settings')
        return self.settings

    def get_map(self):
        self.calls.append('get_map')
        return SimpleNamespace(name='/Game/Carla/Maps/Town02')

    def get_actors(self):
        self.calls.append('get_actors')
        return self.actors


def actor(actor_id, type_id):
    return SimpleNamespace(id=actor_id, type_id=type_id, attributes={'role_name': 'test'})


def test_sensors_make_reactive_workflow_unsupported_and_checks_are_read_only():
    world = World([actor(2, 'sensor.camera.rgb'), actor(1, 'vehicle.audi.tt')])
    report = inspect_checkpoint_capability(world)
    assert report['status'] == 'unsupported'
    assert report['actor_counts'] == {'sensor': 1, 'vehicle': 1}
    assert report['unsupported_reasons'] == ['sensors_outside_reactive_workflow']
    assert [row['id'] for row in report['actors']] == [1, 2]
    assert 'traffic_manager_registration_controller_settings_and_random_state' in report['unknown_conditions']
    assert world.calls == ['get_snapshot', 'get_settings', 'get_map', 'get_actors', 'get_snapshot']


def test_same_frame_cannot_be_called_supported_without_unobservable_history():
    report = inspect_checkpoint_capability(World([actor(1, 'vehicle.audi.tt')]))
    assert report['status'] == 'unknown'
    assert report['same_frame']
    assert not report['unsupported_reasons']


def test_frame_race_overrides_unsupported_and_reports_actual_bounds():
    report = inspect_checkpoint_capability(World([actor(2, 'sensor.other.imu')], frames=(10, 11)))
    assert report['status'] == 'inconsistent'
    assert not report['same_frame']
    assert (report['start_frame'], report['end_frame']) == (10, 11)
    assert 'sensors_outside_reactive_workflow' in report['unsupported_reasons']


def test_async_and_walker_reasons_are_distinct():
    report = inspect_checkpoint_capability(World([actor(3, 'walker.pedestrian.1'),
                                                  actor(4, 'controller.ai.walker')], sync=False))
    assert report['status'] == 'unsupported'
    assert {'synchronous_mode_required', 'walkers_outside_reactive_workflow',
            'walker_controllers_outside_reactive_workflow'} <= set(report['unsupported_reasons'])


def test_actor_enumeration_failure_is_unknown_not_safe():
    class BrokenWorld(World):
        def get_actors(self):
            raise RuntimeError('server actor list unavailable')
    report = inspect_checkpoint_capability(BrokenWorld())
    assert report['status'] == 'unknown'
    assert report['read_errors'] and not report['actors']
