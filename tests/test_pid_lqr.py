from __future__ import annotations

import numpy as np
import pytest

from cbf_course import nominal_lqr, nominal_pid


def test_nominal_pid_applies_saturation() -> None:
    u = nominal_pid(x=3.0, x_ref=0.0, gains={"k_p": 2.0, "u_min": -1.0, "u_max": 1.0})
    assert u == -1.0


def test_nominal_lqr_scalar_feedback() -> None:
    u = nominal_lqr(x=np.array([1.0, -0.5]), K=np.array([2.0, 1.0]))
    assert pytest.approx(u, abs=1e-12) == -1.5


def test_nominal_lqr_dimension_mismatch_raises() -> None:
    with pytest.raises(ValueError):
        nominal_lqr(x=np.array([1.0, 2.0]), K=np.array([1.0, 2.0, 3.0]))
