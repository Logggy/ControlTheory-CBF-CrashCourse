from __future__ import annotations

import numpy as np

from cbf_course import SimConfig, simulate_closed_loop


def test_simulate_closed_loop_is_deterministic() -> None:
    cfg = SimConfig(dt=0.01, horizon=1.0)

    def dynamics(x, u):
        return np.array([-0.8 * x[0] + u])

    def controller(t, x):
        _ = t
        return -1.2 * x[0]

    out1 = simulate_closed_loop([1.0], controller, dynamics, cfg)
    out2 = simulate_closed_loop([1.0], controller, dynamics, cfg)

    np.testing.assert_allclose(out1["x"], out2["x"], atol=1e-12)
    np.testing.assert_allclose(out1["u"], out2["u"], atol=1e-12)


def test_nominal_stable_case_converges_toward_zero() -> None:
    cfg = SimConfig(dt=0.01, horizon=2.0)

    def dynamics(x, u):
        return np.array([u])

    def controller(t, x):
        _ = t
        return -1.5 * x[0]

    out = simulate_closed_loop([1.0], controller, dynamics, cfg)
    assert abs(float(out["x"][-1])) < 0.1
