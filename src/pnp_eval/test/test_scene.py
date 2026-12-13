"""Tests for scene randomisation, outcome classification and detection matching."""
import math
import os

from pnp_eval import scene as sc
import pytest

CELL = sc.load_cell(os.path.join(os.path.dirname(__file__), '..', '..', 'pnp_description',
                                 'config', 'objects.yaml'))


@pytest.mark.parametrize('seed', range(25))
def test_sampled_scenes_are_inside_region_and_separated(seed):
    layout = sc.sample_scene(seed, CELL)
    assert set(layout) == set(CELL['objects'])
    reg = CELL['spawn_region']
    names = sorted(layout)
    for n in names:
        x, y, z, yaw = layout[n]
        assert reg['x'][0] <= x <= reg['x'][1] and reg['y'][0] <= y <= reg['y'][1]
        assert z == pytest.approx(CELL['objects'][n]['size'][2] / 2)
        assert -math.pi <= yaw < math.pi
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            d = math.hypot(layout[a][0] - layout[b][0], layout[a][1] - layout[b][1])
            assert d >= reg['min_separation']


def test_sampling_is_deterministic_per_seed():
    assert sc.sample_scene(7, CELL) == sc.sample_scene(7, CELL)
    assert sc.sample_scene(7, CELL) != sc.sample_scene(8, CELL)


def test_classify_final():
    red_bin = CELL['bins']['red']['center']
    blue_bin = CELL['bins']['blue']['center']
    assert sc.classify_final('obj_red_box', (red_bin[0], red_bin[1], 0.035), CELL) == 'correct_bin'
    assert sc.classify_final('obj_red_box', (blue_bin[0], blue_bin[1], 0.035), CELL) == 'wrong_bin'
    assert sc.classify_final('obj_red_box', (0.5, 0.0, 0.025), CELL) == 'table'
    assert sc.classify_final('obj_red_box', (0.5, 0.0, -0.7), CELL) == 'dropped'
    assert sc.classify_final('obj_red_box', (0.4, 0.0, 0.4), CELL) == 'held'


def test_match_detections_errors_and_symmetry():
    gt = {'obj_blue_cube': (0.5, 0.0, 0.0225, math.radians(10)),
          'obj_red_box': (0.45, 0.1, 0.025, math.radians(170)),
          'obj_red_cyl': (0.6, 0.15, 0.0325, 0.0)}
    dets = [
        {'id': 'blue_0', 'color': 'blue', 'shape': 'box', 'x': 0.503, 'y': 0.004, 'z': 0.022,
         'yaw': math.radians(-80), 'size': [0.045, 0.045, 0.044]},     # 90 deg off = 0 for a cube
        {'id': 'red_0', 'color': 'red', 'shape': 'box', 'x': 0.45, 'y': 0.1, 'z': 0.025,
         'yaw': math.radians(-5), 'size': [0.07, 0.045, 0.05]},       # 175 deg off = 5 for a box
        {'id': 'red_1', 'color': 'red', 'shape': 'box', 'x': 0.30, 'y': -0.2, 'z': 0.02,
         'yaw': 0.0, 'size': [0.05, 0.05, 0.04]},                     # nothing there
    ]
    matches, missed, spurious = sc.match_detections(dets, gt, CELL)
    by = {m['model']: m for m in matches}
    assert by['obj_blue_cube']['xy_error_m'] == pytest.approx(0.005)
    assert by['obj_blue_cube']['yaw_error_deg'] == pytest.approx(0.0, abs=1e-9)
    assert by['obj_red_box']['yaw_error_deg'] == pytest.approx(5.0)
    assert missed == ['obj_red_cyl'] and spurious == ['red_1']


def test_scene_fault():
    from types import SimpleNamespace as NS
    ok = NS(success=True, message='SUCCESS', attempts=[1])
    probe = NS(success=True, message='')
    assert sc.scene_fault(ok, probe, False, []) is None
    assert sc.scene_fault(None, probe, False, []) == 'run_task timed out'
    # detection failed three times in a row: the task aborts and the scene is a fault
    aborted = NS(success=False, message='FAILURE: detection failed 3 times in a row',
                 attempts=[1])
    assert 'detection failed 3 times' in sc.scene_fault(aborted, probe, False, ['obj_red_box'])
    assert 'dead' in sc.scene_fault(ok, None, False, [])
    assert 'failing' in sc.scene_fault(ok, NS(success=False, message='no frame'), False, [])
    assert 'welded' in sc.scene_fault(ok, probe, True, [])
    none = NS(success=True, message='SUCCESS', attempts=[])
    assert 'wedged' in sc.scene_fault(none, probe, False, ['obj_red_box'])
    assert sc.scene_fault(none, probe, False, []) is None


def test_failure_taxonomy():
    assert sc.categorize_attempt('plan_pregrasp', None) == 'planning'
    assert sc.categorize_attempt('timeout', None) == 'timeout'
    good = {'xy_error_m': 0.004, 'yaw_error_deg': 3.0}
    bad = {'xy_error_m': 0.02, 'yaw_error_deg': 3.0}
    assert sc.categorize_attempt('grasp_empty', good) == 'grasp'
    assert sc.categorize_attempt('grasp_empty', bad) == 'perception'
    assert sc.categorize_attempt('grasp_width', {'xy_error_m': 0.0, 'yaw_error_deg': 30}) == \
        'perception'
