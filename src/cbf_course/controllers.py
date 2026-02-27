"""Nominal controllers and observer helpers."""

from __future__ import annotations

import numpy as np


def _clamp(value: float, u_min: float | None, u_max: float | None) -> float:
    if u_min is not None:
        value = max(value, float(u_min))
    if u_max is not None:
        value = min(value, float(u_max))
    return float(value)


def nominal_pid(x: float, x_ref: float, gains: dict) -> float:
    """Scalar PID-like nominal controller.

    Notes
    -----
    This helper is intentionally stateless for notebook readability.
    Integral state should be passed in via `gains["integral"]`.
    """

    k_p = float(gains.get("k_p", 1.0))
    k_i = float(gains.get("k_i", 0.0))
    k_d = float(gains.get("k_d", 0.0))
    integral = float(gains.get("integral", 0.0))
    x_dot = float(gains.get("x_dot", 0.0))
    ref_dot = float(gains.get("ref_dot", 0.0))

    error = float(x) - float(x_ref)
    d_error = x_dot - ref_dot
    u = -k_p * error - k_i * integral - k_d * d_error

    return _clamp(u, gains.get("u_min"), gains.get("u_max"))


def nominal_lqr(x: np.ndarray | list[float], K: np.ndarray | list[float]) -> float:
    """State-feedback control u = -Kx for scalar input."""

    x_vec = np.asarray(x, dtype=float).reshape(-1)
    K_arr = np.asarray(K, dtype=float)

    if K_arr.ndim == 1:
        if K_arr.size != x_vec.size:
            raise ValueError("K and x dimensions do not match.")
        u = -float(K_arr @ x_vec)
    elif K_arr.ndim == 2:
        if K_arr.shape[1] != x_vec.size:
            raise ValueError("K and x dimensions do not match.")
        u = -float((K_arr @ x_vec).reshape(-1)[0])
    else:
        raise ValueError("K must be a vector or 2D matrix.")

    return u


def luenberger_observer_step(
    x_hat: np.ndarray | list[float],
    u: float,
    y: np.ndarray | list[float],
    A: np.ndarray,
    B: np.ndarray,
    C: np.ndarray,
    L: np.ndarray,
    dt: float,
) -> np.ndarray:
    """One Euler step of a continuous-time Luenberger observer."""

    x_hat_vec = np.asarray(x_hat, dtype=float).reshape(-1)
    y_vec = np.asarray(y, dtype=float).reshape(-1)
    A_mat = np.asarray(A, dtype=float)
    B_vec = np.asarray(B, dtype=float).reshape(-1)
    C_mat = np.asarray(C, dtype=float)
    L_mat = np.asarray(L, dtype=float)

    innovation = y_vec - C_mat @ x_hat_vec
    x_hat_dot = A_mat @ x_hat_vec + B_vec * float(u) + L_mat @ innovation
    return x_hat_vec + float(dt) * x_hat_dot


def kalman_scalar_update(
    x_pred: float,
    p_pred: float,
    y: float,
    r_meas: float,
) -> tuple[float, float, float]:
    """Scalar Kalman measurement update.

    Returns
    -------
    x_upd, p_upd, kalman_gain
    """

    denom = p_pred + r_meas
    if denom <= 0.0:
        raise ValueError("p_pred + r_meas must be positive.")
    k_gain = p_pred / denom
    x_upd = x_pred + k_gain * (y - x_pred)
    p_upd = (1.0 - k_gain) * p_pred
    return float(x_upd), float(p_upd), float(k_gain)
