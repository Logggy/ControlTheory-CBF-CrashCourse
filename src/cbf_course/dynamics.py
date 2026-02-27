"""Dynamics models used across course chapters."""

from __future__ import annotations

import numpy as np


ArrayLike = np.ndarray


def single_integrator_dynamics(x: ArrayLike, u: float) -> np.ndarray:
    """1D single integrator model: x_dot = u."""

    _ = x
    return np.array([float(u)], dtype=float)


def double_integrator_dynamics(x: ArrayLike, u: float) -> np.ndarray:
    """Double integrator model: [p_dot, v_dot] = [v, u]."""

    x_vec = np.asarray(x, dtype=float).reshape(-1)
    if x_vec.size != 2:
        raise ValueError("double_integrator_dynamics expects a 2-state vector.")
    return np.array([x_vec[1], float(u)], dtype=float)


def linear_dynamics(A: ArrayLike, B: ArrayLike, x: ArrayLike, u: float) -> np.ndarray:
    """Linear control-affine dynamics x_dot = A x + B u."""

    A_mat = np.asarray(A, dtype=float)
    B_vec = np.asarray(B, dtype=float).reshape(-1)
    x_vec = np.asarray(x, dtype=float).reshape(-1)
    return A_mat @ x_vec + B_vec * float(u)
