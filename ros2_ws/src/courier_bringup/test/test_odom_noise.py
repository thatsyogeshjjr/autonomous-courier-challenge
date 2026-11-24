import math

from courier_bringup.odom_noise import NoiseModel


def drive_square(model, step=0.01):
    """Feed a 2 m x 2 m square (true poses) and return the final noisy pose."""
    x = y = yaw = 0.0
    out = model.update(x, y, yaw)
    for _ in range(4):
        for _ in range(int(2.0 / step)):
            x += step * math.cos(yaw)
            y += step * math.sin(yaw)
            out = model.update(x, y, yaw)
        for _ in range(50):
            yaw += (math.pi / 2) / 50
            out = model.update(x, y, yaw)
    return out, (x, y, yaw)


def test_zero_noise_reproduces_odometry():
    noisy, true = drive_square(NoiseModel(0.0, 0.0, 0.0))
    assert math.hypot(noisy[0] - true[0], noisy[1] - true[1]) < 1e-9


def test_noise_accumulates_and_is_seeded():
    a, true = drive_square(NoiseModel(0.05, 0.05, 0.03, seed=1))
    b, _ = drive_square(NoiseModel(0.05, 0.05, 0.03, seed=1))
    c, _ = drive_square(NoiseModel(0.05, 0.05, 0.03, seed=2))
    assert a == b
    assert a != c
    assert math.hypot(a[0] - true[0], a[1] - true[1]) > 1e-3


def test_higher_level_drifts_more_on_average():
    def mean_err(s):
        errs = []
        for seed in range(20):
            n, t = drive_square(NoiseModel(*s, seed=seed))
            errs.append(math.hypot(n[0] - t[0], n[1] - t[1]))
        return sum(errs) / len(errs)
    assert mean_err((0.10, 0.10, 0.06)) > mean_err((0.02, 0.02, 0.01))
