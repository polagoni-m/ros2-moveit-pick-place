"""Unit tests for the RGB-D segmentation / pose estimation on synthetic clouds."""
import math

import numpy as np
import pytest

from pnp_perception import segmentation as seg
from pnp_perception.synthetic import intrinsics, look_down_pose, render, SynthObject

K = intrinsics()
T = look_down_pose()


def _match(estimates, obj):
    same = [e for e in estimates if e.color == obj.color]
    assert same, f'no {obj.color} detection'
    return min(same, key=lambda e: math.hypot(e.position[0] - obj.x, e.position[1] - obj.y))


def test_backproject_center_pixel_is_on_optical_axis():
    depth = np.full((480, 640), 2.0, np.float32)
    pts = seg.backproject(depth, K)
    assert np.allclose(pts[240, 320], [0.0, 0.0, 2.0])
    # one pixel to the right moves +x by z / fx
    assert pts[240, 321][0] == pytest.approx(2.0 / K[0, 0])


def test_ransac_recovers_tilted_plane_with_outliers():
    rng = np.random.default_rng(1)
    n = np.array([0.05, -0.03, 1.0])
    n /= np.linalg.norm(n)
    xy = rng.uniform(-0.5, 0.5, (2000, 2))
    z = -(n[0] * xy[:, 0] + n[1] * xy[:, 1] + 0.02) / n[2]
    pts = np.column_stack((xy, z)) + rng.normal(0, 0.001, (2000, 3))
    outliers = rng.uniform(-0.5, 0.5, (600, 3)) + [0, 0, 0.3]
    plane, inliers = seg.fit_plane_ransac(np.vstack((pts, outliers)), 100, 0.004, rng)
    assert plane.normal @ n > 0.999
    assert plane.d == pytest.approx(0.02, abs=0.002)
    assert inliers[:2000].mean() > 0.95 and inliers[2000:].mean() < 0.02


def test_single_box_pose_and_size():
    box = SynthObject('red', 'box', 0.52, 0.06, math.radians(30), (0.07, 0.045, 0.05))
    rgb, depth = render([box], K, T)
    est, plane, _ = seg.detect_objects(rgb, depth, K, T)
    assert len(est) == 1
    e = est[0]
    assert e.shape == 'box' and e.color == 'red' and e.id == 'red_0'
    assert np.linalg.norm(e.position[:2] - [box.x, box.y]) < 0.004
    assert e.position[2] == pytest.approx(0.025, abs=0.004)
    assert seg.yaw_error(e.yaw, box.yaw, math.pi) < math.radians(3)
    assert e.size[0] == pytest.approx(0.07, abs=0.005)
    assert e.size[1] == pytest.approx(0.045, abs=0.005)
    assert e.size[2] == pytest.approx(0.05, abs=0.004)
    assert abs(plane.d) < 0.002


def test_cylinder_is_classified_and_sized():
    cyl = SynthObject('green', 'cylinder', 0.45, -0.12, 0.0, (0.05, 0.05, 0.07))
    rgb, depth = render([cyl], K, T)
    est, _, _ = seg.detect_objects(rgb, depth, K, T)
    assert len(est) == 1 and est[0].shape == 'cylinder'
    assert np.linalg.norm(est[0].position[:2] - [cyl.x, cyl.y]) < 0.004
    assert est[0].size[0] == pytest.approx(0.05, abs=0.005)


def test_cube_yaw_modulo_quarter_turn():
    cube = SynthObject('blue', 'box', 0.60, 0.15, math.radians(-25), (0.045, 0.045, 0.045))
    rgb, depth = render([cube], K, T)
    est, _, _ = seg.detect_objects(rgb, depth, K, T)
    assert est[0].shape == 'box'
    assert seg.yaw_error(est[0].yaw, cube.yaw, math.pi / 2) < math.radians(4)


def test_two_instances_of_same_colour_are_separated():
    objs = [SynthObject('red', 'box', 0.45, 0.10, 0.3, (0.07, 0.045, 0.05)),
            SynthObject('red', 'cylinder', 0.60, -0.05, 0.0, (0.044, 0.044, 0.065)),
            SynthObject('blue', 'box', 0.40, -0.15, -0.4, (0.045, 0.045, 0.045))]
    rgb, depth = render(objs, K, T, depth_noise=0.001)
    est, _, _ = seg.detect_objects(rgb, depth, K, T)
    assert sorted(e.id for e in est) == ['blue_0', 'red_0', 'red_1']
    for o in objs:
        e = _match(est, o)
        assert e.shape == o.shape
        assert np.linalg.norm(e.position[:2] - [o.x, o.y]) < 0.006


def test_objects_outside_roi_are_ignored():
    inside = SynthObject('green', 'cylinder', 0.5, 0.0, 0.0, (0.05, 0.05, 0.07))
    outside = SynthObject('red', 'box', 0.5, -0.45, 0.0, (0.07, 0.045, 0.05))   # in a bin
    rgb, depth = render([inside, outside], K, T)
    est, _, _ = seg.detect_objects(rgb, depth, K, T)
    assert [e.color for e in est] == ['green']


def test_tilted_camera_still_estimates_position():
    Tt = look_down_pose(x=0.45, z=0.95, tilt=math.radians(12))
    box = SynthObject('red', 'box', 0.55, 0.0, 0.8, (0.07, 0.045, 0.05))
    rgb, depth = render([box], K, Tt)
    est, _, _ = seg.detect_objects(rgb, depth, K, Tt)
    assert len(est) == 1
    assert np.linalg.norm(est[0].position[:2] - [box.x, box.y]) < 0.008
    assert seg.yaw_error(est[0].yaw, box.yaw, math.pi) < math.radians(5)


def test_empty_table_gives_no_detections():
    rgb, depth = render([], K, T)
    est, plane, _ = seg.detect_objects(rgb, depth, K, T)
    assert est == [] and plane is not None


@pytest.mark.parametrize('a,b,period,expected', [
    (0.1, -0.1, 2 * math.pi, 0.2),
    (math.pi - 0.05, -math.pi + 0.05, math.pi, 0.1),
    (math.radians(88), math.radians(-2), math.pi / 2, 0.0),
])
def test_yaw_error_respects_symmetry(a, b, period, expected):
    assert seg.yaw_error(a, b, period) == pytest.approx(expected, abs=1e-9)


def test_realistic_depth_noise_does_not_bias_height():
    # 5 mm depth noise, as configured on the Gazebo RGB-D sensor
    objs = [SynthObject('red', 'box', 0.45, 0.10, 0.3, (0.07, 0.045, 0.05)),
            SynthObject('green', 'cylinder', 0.62, -0.15, 0.0, (0.05, 0.05, 0.07))]
    rgb, depth = render(objs, K, T, depth_noise=0.005, seed=3)
    est, plane, _ = seg.detect_objects(rgb, depth, K, T)
    assert len(est) == 2
    assert abs(plane.d) < 0.002 and plane.normal[2] > 0.9999
    for o in objs:
        e = _match(est, o)
        assert e.size[2] == pytest.approx(o.size[2], abs=0.003)
        assert np.linalg.norm(e.position[:2] - [o.x, o.y]) < 0.006
