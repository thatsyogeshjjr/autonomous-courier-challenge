import math

from courier_bringup.eval_utils import (
    distance, efficiency, min_valid_range, path_length, PathAccumulator, world_to_map,
    wrap_angle, yaw_from_quaternion)


def test_yaw_from_quaternion():
    half = math.radians(90.0) / 2
    assert math.isclose(yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)), math.pi / 2)
    assert yaw_from_quaternion(0, 0, 0, 1) == 0.0


def test_wrap_angle():
    assert math.isclose(wrap_angle(3 * math.pi / 2), -math.pi / 2)
    assert math.isclose(wrap_angle(-3 * math.pi / 2), math.pi / 2)


def test_path_length_square():
    pts = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
    assert math.isclose(path_length(pts), 4.0)
    assert path_length([(1, 1)]) == 0.0


def test_path_accumulator_ignores_jitter():
    acc = PathAccumulator(min_step=0.01)
    for _ in range(100):
        acc.add(0.0, 0.001)
        acc.add(0.0, 0.0)
    assert acc.length == 0.0
    acc.add(1.0, 0.0)
    assert math.isclose(acc.length, 1.0, abs_tol=1e-5)


def test_world_to_map():
    assert world_to_map(3.0, -3.0) == (0.0, 0.0)
    assert distance(world_to_map(5.0, -3.0), (2.0, 0.0)) < 1e-12


def test_min_valid_range():
    assert min_valid_range([0.05, 2.0, float('inf'), 1.5, 30.0], 0.1, 10.0) == 1.5
    assert min_valid_range([float('nan')], 0.1, 10.0) == math.inf


def test_efficiency():
    assert efficiency(8.0, 10.0) == 0.8
    assert math.isnan(efficiency(1.0, 0.0))


def test_body_clearance():
    from courier_bringup.eval_utils import FRONT_LIDAR, body_clearance, rect_distance, scan_points
    assert rect_distance(0.0, 0.0) == 0.0
    assert math.isclose(rect_distance(1.27, 0.0), 1.0)
    assert math.isclose(rect_distance(0.27 + 0.3, 0.29 + 0.4), 0.5)
    # A single return straight ahead of the front lidar at 1.0 m:
    # 0.221 + 1.0 - 0.27 from the body.
    pts = scan_points([1.0], 0.0, 0.01, 0.05, 10.0, FRONT_LIDAR)
    assert math.isclose(body_clearance(pts), 0.951)
    assert body_clearance([]) == math.inf


def test_cloud_flatten():
    import numpy as np
    from courier_bringup.cloud_to_scan import flatten
    pts = np.array([
        [2.0, 0.0, 0.0],     # ahead, kept
        [3.0, 0.0, 0.1],     # same bearing, farther: min keeps 2.0
        [0.0, 5.0, -0.5],    # below the band (floor): dropped
        [0.1, 0.0, 0.0],     # on the robot body: dropped
        [-4.0, 0.0, 0.2],    # behind, kept
    ])
    out = flatten(pts, -0.35, 0.30, 0.05, 20.0, 360)
    assert np.isclose(out[180], 2.0)          # bearing 0 -> bin 180 of 360 from -pi
    assert np.isclose(out[0], 4.0) or np.isclose(out[359], 4.0)
    assert np.isinf(out).sum() == 358
