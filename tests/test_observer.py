from __future__ import annotations

import numpy as np

from cbf_course import kalman_scalar_update, luenberger_observer_step


def test_luenberger_observer_reduces_position_error() -> None:
    dt = 0.01
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([0.0, 1.0])
    C = np.array([[1.0, 0.0]])
    L = np.array([[5.0], [9.0]])

    x_true = np.array([1.0, 0.0])
    x_hat = np.array([0.0, -0.5])

    err0 = float(np.linalg.norm(x_true - x_hat))

    for _ in range(150):
        y = C @ x_true
        u = -2.0 * x_hat[0] - 1.0 * x_hat[1]
        x_hat = luenberger_observer_step(x_hat, u, y, A, B, C, L, dt)
        x_true = x_true + dt * (A @ x_true + B * u)

    errf = float(np.linalg.norm(x_true - x_hat))
    assert errf < err0


def test_kalman_scalar_update_outputs_valid_covariance_reduction() -> None:
    x_upd, p_upd, k_gain = kalman_scalar_update(x_pred=1.0, p_pred=2.0, y=0.0, r_meas=0.5)
    assert 0.0 < k_gain < 1.0
    assert p_upd < 2.0
    assert x_upd < 1.0
