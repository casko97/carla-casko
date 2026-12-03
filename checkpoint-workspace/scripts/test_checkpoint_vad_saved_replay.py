import hashlib
import json

import pytest
import probe_checkpoint_vad_saved_replay as probe


def make_source(path):
    values = {
        'checkpoint_recipe.json': {'map': 'Town02', 'actors': []},
        'source_reference.json': [{'source_frame': 11, 'state': {}, 'navigation': {}},
                                  {'source_frame': 12, 'state': {}, 'navigation': {}}],
        'continuation_actions.json': [{'brake': 1.0}, {'throttle': .2}],
    }
    hashes = {}
    for name, value in values.items():
        raw = json.dumps(value).encode()
        (path / name).write_bytes(raw)
        hashes[name] = hashlib.sha256(raw).hexdigest()
    report = {'scope': 'controlled Town02 reactive prefix, fresh-episode reconstruction',
              'success': True, 'continuation_ticks': 2, 'checkpoint_source_frame': 10,
              'recipe_sha256': hashes['checkpoint_recipe.json'],
              'source_reference_sha256': hashes['source_reference.json'],
              'continuation_actions_sha256': hashes['continuation_actions.json']}
    (path / 'report.json').write_text(json.dumps(report))
    return report


def test_saved_source_is_digest_and_frame_checked(tmp_path, monkeypatch):
    make_source(tmp_path)
    monkeypatch.setattr(probe.experiment, 'validate_recipe', lambda recipe: recipe)
    called = []
    monkeypatch.setattr(probe.reactive, 'validate_prefix', lambda actions, map_name, specs: called.append(actions))
    _, _, frames, actions = probe.read_source(tmp_path)
    assert len(frames) == len(actions) == 2 and called == [actions]


def test_tampering_is_rejected_before_loading_recipe(tmp_path, monkeypatch):
    make_source(tmp_path)
    (tmp_path / 'continuation_actions.json').write_text('[]')
    called = []
    monkeypatch.setattr(probe.experiment, 'validate_recipe', lambda recipe: called.append(recipe))
    with pytest.raises(ValueError, match='digest mismatch'):
        probe.read_source(tmp_path)
    assert not called


def test_nonconsecutive_reference_is_rejected_even_with_matching_digest(tmp_path, monkeypatch):
    report = make_source(tmp_path)
    frames = [{'source_frame': 11, 'state': {}, 'navigation': {}},
              {'source_frame': 13, 'state': {}, 'navigation': {}}]
    raw = json.dumps(frames).encode()
    (tmp_path / 'source_reference.json').write_bytes(raw)
    report['source_reference_sha256'] = hashlib.sha256(raw).hexdigest()
    (tmp_path / 'report.json').write_text(json.dumps(report))
    monkeypatch.setattr(probe.experiment, 'validate_recipe', lambda recipe: recipe)
    with pytest.raises(ValueError, match='nonconsecutive'):
        probe.read_source(tmp_path)
