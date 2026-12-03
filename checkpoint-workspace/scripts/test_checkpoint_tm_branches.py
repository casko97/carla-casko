import pytest
from probe_checkpoint_tm_branches import compare_branches, exact_navigation, navigation_errors


def row(ego, traffic, throttle, brake, gps=0.):
    return {'state': {'vehicles': {'expert': {'location': [ego, 0., 0.]},
                                   'traffic_new': {'location': [traffic, 0., 0.]}},
                      'traffic_control': {'traffic_new': {'throttle': throttle, 'brake': brake}}},
            'navigation': {'GPS': [gps], 'IMU': [0.], 'SPEED': [0.]}, 'distance_m': abs(ego-traffic)}


def test_branch_interaction_reports_first_control_change_and_distances():
    hold = [row(0., -10., .8, 0.), row(0., -9., 0., 1.)]
    move = [row(.2, -10., .8, 0.), row(2., -9.5, .8, 0.)]
    measured = compare_branches(hold, move)
    assert measured['first_tm_throttle_difference_tick'] == 2
    assert measured['first_tm_brake_difference_tick'] == 2
    assert measured['max_ego_position_difference_m'] == 2.
    assert measured['max_tm_position_difference_m'] == .5
    assert measured['minimum_center_distance_m'] == {'hold': 9., 'move': 10.2}


def test_navigation_comparison_requires_matching_lengths_and_reports_errors():
    a, b = [row(0., -10., 0., 1.)], [row(0., -10., 0., 1., gps=.1)]
    errors = navigation_errors(a, b)
    assert errors['GPS'] == [.1]
    assert not exact_navigation(errors)
    with pytest.raises(ValueError):
        navigation_errors(a, [])
    with pytest.raises(ValueError):
        compare_branches(a, [])


def test_unsupported_capture_camera_fails_before_ticking():
    from probe_checkpoint_tm_lifecycle import step
    with pytest.raises(ValueError, match='unsupported comparison camera'):
        step(None, None, None, None, None, None, capture_front=True, capture_camera='unknown')
