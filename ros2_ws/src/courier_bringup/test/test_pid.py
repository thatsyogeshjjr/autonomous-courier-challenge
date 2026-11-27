"""
Controller verification for courier_bringup.pid.PID against a known first-order plant.

These tests check the controller implementation on a simple model
(tau * dy/dt = u - y). They do not characterise the Tugbot wheels.
"""

from courier_bringup.pid import PID


def simulate(controller, reference, steps, dt=0.01, tau=0.5, plant_gain=1.0):
    y = 0.0
    history = []
    for _ in range(steps):
        u = controller.update(reference, y, dt)
        y += dt * (plant_gain * u - y) / tau
        history.append((u, y))
    return history


def test_proportional_only_leaves_steady_state_error():
    history = simulate(PID(kp=2.0), reference=1.0, steps=2000)
    final_y = history[-1][1]
    # Steady state for u = kp (r - y): y = kp / (1 + kp) * r
    assert abs(final_y - 2.0 / 3.0) < 0.01


def test_pi_removes_steady_state_error():
    history = simulate(PID(kp=2.0, ki=2.0), reference=1.0, steps=4000)
    assert abs(history[-1][1] - 1.0) < 0.01


def test_output_limits_are_respected():
    history = simulate(PID(kp=10.0, ki=5.0, out_min=-1.0, out_max=1.0), reference=5.0, steps=500)
    assert all(-1.0 <= u <= 1.0 for u, _ in history)


def test_anti_windup_bounds_integral_during_saturation():
    controller = PID(kp=1.0, ki=5.0, out_min=-1.0, out_max=1.0)
    # Reference far out of reach: the output saturates at 1.0 for many steps.
    for _ in range(5000):
        controller.update(reference=10.0, measurement=0.0, dt=0.01)
    # Without anti-windup the integral would be ~ 10 * 50 = 500; clamping keeps it near the
    # value that puts the output at the limit.
    assert controller.integral < 1.0


def test_anti_windup_recovers_quickly_after_saturation():
    controller = PID(kp=1.0, ki=5.0, out_min=-1.0, out_max=1.0)
    y = 0.0
    dt, tau = 0.01, 0.5
    # Drive into saturation: the reference is out of reach, so u stays at the limit.
    for _ in range(1000):
        u = controller.update(reference=10.0, measurement=y, dt=dt)
        y += dt * (u - y) / tau
    # Reference drops to a reachable value. Closed loop with the plant: output must
    # come off the limit and settle near the new reference within a few seconds.
    settled = []
    for _ in range(600):
        u = controller.update(reference=0.5, measurement=y, dt=dt)
        y += dt * (u - y) / tau
        settled.append(u)
    assert settled[-1] < 1.0
    assert abs(y - 0.5) < 0.05


def test_derivative_term_responds_to_error_change():
    controller = PID(kp=0.0, ki=0.0, kd=1.0)
    controller.update(reference=0.0, measurement=0.0, dt=0.1)
    out = controller.update(reference=0.0, measurement=-0.5, dt=0.1)  # error rises from 0 to 0.5
    assert abs(out - 5.0) < 1e-9


def test_invalid_inputs_raise():
    try:
        PID(kp=1.0, out_min=1.0, out_max=0.0)
    except ValueError:
        pass
    else:
        raise AssertionError('expected ValueError for inverted limits')
    try:
        PID(kp=1.0).update(0.0, 0.0, dt=0.0)
    except ValueError:
        pass
    else:
        raise AssertionError('expected ValueError for dt <= 0')


def test_windup_without_anti_windup_overshoots_more():
    """Saturated first-order plant: disabling anti-windup must accumulate more integral."""
    from courier_bringup.pid import PID

    def run(aw):
        pid = PID(0.5, 4.0, 0.0, -0.5, 0.5, anti_windup=aw)
        y, peak = 0.0, 0.0
        for _ in range(400):  # 4 s at 100 Hz; plant rate-limited to 1 unit/s
            u = 1.0 + pid.update(1.0, y, 0.01)
            y += max(-0.01, min(0.01, u - y))
            peak = max(peak, y)
        return pid.integral, peak

    i_on, peak_on = run(True)
    i_off, peak_off = run(False)
    assert i_off > i_on
    assert peak_off >= peak_on
