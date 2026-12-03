import hashlib
import json

import pytest
import probe_checkpoint_tm_lifecycle_saved_replay as probe


def make_source(path):
    journal = {'actors': [], 'frames': [{'events': [], 'control': {'brake': 1.0}},
                                        {'events': [{'action': 'spawn', 'label': 'car'}], 'control': {'brake': 1.0}}]}
    values = {'lifecycle_recipe.json': json.dumps({'map': 'Town02', 'journal': journal}).encode(),
              'source_reference.json': json.dumps({'prefix': [{'source_frame': 9, 'state': {}, 'navigation': {}},
                                                              {'source_frame': 10, 'state': {}, 'navigation': {}}],
                                                   'continuation': [{'source_frame': 11, 'state': {}, 'navigation': {}}],
                                                   'actions': [{'throttle': .2}]}).encode(),
              'source_vs_reconstructed.mp4': b'video'}
    for name, raw in values.items():
        (path / name).write_bytes(raw)
    report = {'scope': 'controlled Town02 reactive TM lifecycle prefix with sensor suite', 'success': True,
              'source_episode': 1, 'source_checkpoint_frame': 10, 'continuation_ticks': 1,
              'lifecycle_events': [{'prefix_tick': 2, 'action': 'spawn', 'label': 'car'}],
              'recipe_sha256': hashlib.sha256(values['lifecycle_recipe.json']).hexdigest(),
              'source_reference_sha256': hashlib.sha256(values['source_reference.json']).hexdigest(),
              'source_video_sha256': hashlib.sha256(values['source_vs_reconstructed.mp4']).hexdigest()}
    (path / 'report.json').write_text(json.dumps(report))
    return report


def test_saved_source_checks_digests_and_infers_legacy_history(tmp_path, monkeypatch):
    make_source(tmp_path)
    monkeypatch.setattr(probe.lifecycle, 'validate_recipe', lambda recipe: recipe)
    monkeypatch.setattr(probe.multi, 'validate_scenario', lambda *args: None)
    report, _, reference = probe.read_source(tmp_path)
    assert report['video_source_history_inferred'] and report['video_source_history_frames'] == 1
    assert len(reference['actions']) == 1


def test_tampered_reference_is_rejected_before_recipe_validation(tmp_path, monkeypatch):
    make_source(tmp_path)
    (tmp_path / 'source_reference.json').write_text('{}')
    called = []
    monkeypatch.setattr(probe.lifecycle, 'validate_recipe', lambda value: called.append(value))
    with pytest.raises(ValueError, match='digest mismatch'):
        probe.read_source(tmp_path)
    assert not called


def test_nonconsecutive_reference_fails_even_with_matching_digest(tmp_path, monkeypatch):
    report = make_source(tmp_path)
    path = tmp_path / 'source_reference.json'
    data = json.loads(path.read_text())
    data['continuation'][0]['source_frame'] = 12
    raw = json.dumps(data).encode()
    path.write_bytes(raw)
    report['source_reference_sha256'] = hashlib.sha256(raw).hexdigest()
    (tmp_path / 'report.json').write_text(json.dumps(report))
    monkeypatch.setattr(probe.lifecycle, 'validate_recipe', lambda recipe: recipe)
    with pytest.raises(ValueError, match='nonconsecutive'):
        probe.read_source(tmp_path)


def test_close_following_source_is_accepted_without_weakening_integrity_checks(tmp_path, monkeypatch):
    report = make_source(tmp_path)
    report['scope'] = 'controlled Town02 close-following TM lifecycle prefix with sensor suite'
    (tmp_path / 'report.json').write_text(json.dumps(report))
    monkeypatch.setattr(probe.lifecycle, 'validate_recipe', lambda recipe: recipe)
    monkeypatch.setattr(probe.multi, 'validate_scenario', lambda *args: None)
    checked, _, _ = probe.read_source(tmp_path)
    assert checked['scope'] == report['scope']
    (tmp_path / 'source_reference.json').write_text('{}')
    with pytest.raises(ValueError, match='digest mismatch'):
        probe.read_source(tmp_path)
