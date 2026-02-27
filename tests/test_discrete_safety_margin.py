from __future__ import annotations

import numpy as np

from cbf_course import CBFConfig, ConstraintBounds, cbf_filter_1d, discrete_safety_margin_warning, nominal_pid, simulate_closed_loop
from cbf_course.types import SimConfig


def _run_case(dt: float) -> float:
    sim_cfg = SimConfig(dt=dt, horizon=1.6)
    cbf_cfg = CBFConfig(gamma=2.0, bounds=ConstraintBounds(u_min=-3.0, u_max=3.0))

    def dynamics(x, u):
        return np.array([u])

    def controller(t, x):
        _ = t
        u_nom = nominal_pid(float(x[0]), x_ref=-1.0, gains={"k_p": 2.0, "u_min": -3.0, "u_max": 3.0})
        return cbf_filter_1d(u_nom=u_nom, x=float(x[0]), cfg=cbf_cfg)

    out = simulate_closed_loop([0.02], controller, dynamics, sim_cfg)
    return float(np.min(out["x"]))


def test_large_dt_reduces_sampled_safety_margin() -> None:
    fine_margin = _run_case(dt=0.02)
    coarse_margin = _run_case(dt=0.8)

    assert coarse_margin <= fine_margin
    assert discrete_safety_margin_warning(coarse_margin, threshold=1e-3)
