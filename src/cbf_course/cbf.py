"""Control Barrier Function helpers."""

from __future__ import annotations

from typing import Callable

import numpy as np

from .types import CBFConfig


def _finite_difference_gradient(
    h: Callable[[np.ndarray], float],
    x: np.ndarray,
    eps: float = 1e-6,
) -> np.ndarray:
    grad = np.zeros_like(x, dtype=float)
    for idx in range(x.size):
        perturb = np.zeros_like(x)
        perturb[idx] = eps
        grad[idx] = (h(x + perturb) - h(x - perturb)) / (2.0 * eps)
    return grad


def lie_derivatives_h(
    x: float | np.ndarray | list[float],
    f: Callable[[np.ndarray], np.ndarray],
    g: Callable[[np.ndarray], np.ndarray],
    h: Callable[[np.ndarray], float],
) -> tuple[float, float]:
    """Compute Lie derivatives L_f h and L_g h for scalar-input systems."""

    x_vec = np.asarray(x, dtype=float).reshape(-1)
    grad_h = _finite_difference_gradient(h, x_vec)
    f_vec = np.asarray(f(x_vec), dtype=float).reshape(-1)
    g_vec = np.asarray(g(x_vec), dtype=float).reshape(-1)

    if f_vec.size != x_vec.size or g_vec.size != x_vec.size:
        raise ValueError("f(x) and g(x) must match the state dimension.")

    lf_h = float(grad_h @ f_vec)
    lg_h = float(grad_h @ g_vec)
    return lf_h, lg_h


def cbf_filter_1d(u_nom: float, x: float, cfg: CBFConfig) -> float:
    """Analytic CBF filter for x_dot = u with safe set h(x)=x>=0.

    Constraint:
        u + gamma*x >= 0  => u >= -gamma*x
    """

    u_lower = max(cfg.bounds.u_min, -cfg.gamma * float(x))
    u_upper = cfg.bounds.u_max

    if u_lower > u_upper:
        # Infeasible limits. Choose most safety-preserving admissible action.
        return float(u_upper)

    return float(np.clip(u_nom, u_lower, u_upper))


def cbf_condition_value(
    x: float,
    u: float,
    gamma: float,
) -> float:
    """Evaluate h_dot + gamma*h for 1D h(x)=x, x_dot=u."""

    return float(u + gamma * x)
