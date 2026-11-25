import copy
import pytest
import checkpoint_six_camera_experiment as six


def test_camera_rig_is_exact_and_fail_closed():
    configs = six.camera_configs()
    assert [s['id'] for s in configs] == ['CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT',
                                          'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT']
    assert all((s['image_size_x'], s['image_size_y']) == (1600, 900) for s in configs)
    assert configs[3]['fov'] == 110
    clone = six.validate_camera_configs(configs)
    clone[0]['transform']['x'] = -100
    assert configs[0]['transform']['x'] == .8
    for altered in (configs[:-1], list(reversed(configs)), copy.deepcopy(configs)):
        if len(altered) == 6 and altered[0]['id'] == 'CAM_FRONT':
            altered[0]['fov'] = 80
        with pytest.raises(ValueError, match='six-camera'):
            six.validate_camera_configs(altered)


def test_rejects_a_camera_that_skips_the_synchronous_frame(monkeypatch):
    from types import SimpleNamespace
    from queue import Queue
    monkeypatch.setattr(six, 'sample', lambda *_: {})
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=12))
    images = Queue()
    images.put(SimpleNamespace(frame=13))
    with pytest.raises(RuntimeError, match='skipped frame 12'):
        six.step(None, world, {}, {}, {'CAM_FRONT': images})


def test_rejects_an_image_with_wrong_dimensions(monkeypatch):
    from types import SimpleNamespace
    from queue import Queue
    monkeypatch.setattr(six, 'sample', lambda *_: {})
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=12))
    images = Queue()
    images.put(SimpleNamespace(frame=12, width=640, height=360))
    with pytest.raises(RuntimeError, match='dimensions differ'):
        six.step(None, world, {}, {}, {'CAM_FRONT': images})
