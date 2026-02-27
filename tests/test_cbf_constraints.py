from __future__ import annotations

import numpy as np

from cbf_course import CBFConfig, ConstraintBounds, cbf_filter_1d, nominal_pid, simulate_closed_loop
from cbf_course.types import SimConfig


def test_cbf_keeps_near_boundary_state_nonnegative() -> None:
    sim_cfg = SimConfig(dt=0.02, horizon=2.0)
    cbf_cfg = CBFConfig(gamma=2.0, bounds=ConstraintBounds(u_min=-3.0, u_max=3.0))

    def dynamics(x, u):
        return np.array([u])

    def controller(t, x):
        _ = t
        u_nom = nominal_pid(float(x[0]), x_ref=-1.0, gains={"k_p": 2.0, "u_min": -3.0, "u_max": 3.0})
        return cbf_filter_1d(u_nom=u_nom, x=float(x[0]), cfg=cbf_cfg)

    out = simulate_closed_loop([1e-4], controller, dynamics, sim_cfg)
    assert float(np.min(out["x"])) >= -1e-6


def test_nominal_without_cbf_violates_safety_under_stress() -> None:
    sim_cfg = SimConfig(dt=0.02, horizon=2.0)

    def dynamics(x, u):
        return np.array([u])

    def controller(t, x):
        _ = t
        return nominal_pid(float(x[0]), x_ref=-1.0, gains={"k_p": 2.0, "u_min": -3.0, "u_max": 3.0})

    out = simulate_closed_loop([0.2], controller, dynamics, sim_cfg)
    assert float(np.min(out["x"])) < -1e-3
