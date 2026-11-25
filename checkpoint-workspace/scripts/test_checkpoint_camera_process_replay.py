"""Integrity and preflight tests for persisted camera experiment inputs."""
import json
import zipfile

import cv2
import numpy as np
import pytest

import checkpoint_camera_process_replay as process


def make_source(path, monkeypatch):
    monkeypatch.setattr(process.reactive, 'validate_recipe', lambda recipe, **kwargs: recipe)
    config = {'schema': 'experimental-rgb-camera-v1', 'blueprint': 'sensor.camera.rgb',
              'attachment': 'expert', 'transform': {'x': 1.5, 'y': 0., 'z': 1.6,
              'pitch': 0., 'yaw': 0., 'roll': 0.}, 'image_size_x': 640,
              'image_size_y': 360, 'fov': 80, 'sensor_tick': 0.}
    (path / 'checkpoint.json').write_text(json.dumps({'experimental_camera': config}))
    recipe_hash = process.digest((path / 'checkpoint.json').read_bytes())
    (path / 'reference.json').write_text(json.dumps({'checkpoint_frame': 100,
        'checkpoint_sha256': recipe_hash, 'frames': [{'source_frame': 101}]}))
    ok, png = cv2.imencode('.png', np.zeros((360, 640, 3), dtype=np.uint8))
    assert ok
    with zipfile.ZipFile(path / 'camera_frames.zip', 'w') as archive:
        archive.writestr('000000.png', png.tobytes())
    (path / 'original.mp4').write_bytes(b'video')
    names = ('checkpoint.json', 'reference.json', 'camera_frames.zip', 'original.mp4')
    (path / 'manifest.json').write_text(json.dumps({'schema': 'camera-process-replay-v1',
        'sha256': {name: process.digest((path / name).read_bytes()) for name in names}}))


def test_valid_persisted_inputs_and_lossless_reference_images(tmp_path, monkeypatch):
    make_source(tmp_path, monkeypatch)
    recipe, reference, blobs = process.read_inputs(tmp_path)
    assert recipe['experimental_camera']['attachment'] == 'expert'
    images = process.load_images(blobs['camera_frames.zip'], reference['frames'])
    assert len(images) == 1 and not images[0].any()


def test_tampered_artifacts_are_rejected_before_reconstruction(tmp_path, monkeypatch):
    make_source(tmp_path, monkeypatch)
    (tmp_path / 'reference.json').write_text('{}')
    with pytest.raises(ValueError, match='reference digest mismatch'):
        process.read_inputs(tmp_path)


def test_reference_must_start_at_checkpoint_and_be_consecutive(tmp_path, monkeypatch):
    make_source(tmp_path, monkeypatch)
    reference_path = tmp_path / 'reference.json'
    reference = json.loads(reference_path.read_text())
    reference['frames'][0]['source_frame'] = 103
    reference_path.write_text(json.dumps(reference))
    manifest_path = tmp_path / 'manifest.json'
    manifest = json.loads(manifest_path.read_text())
    manifest['sha256']['reference.json'] = process.digest(reference_path.read_bytes())
    manifest_path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match='not consecutive'):
        process.read_inputs(tmp_path)
