"""Linear systems utilities used by modeling chapters."""

from __future__ import annotations

import numpy as np


def controllability_matrix(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """Build controllability matrix [B, AB, A^2B, ...]."""

    A_mat = np.asarray(A, dtype=float)
    B_mat = np.asarray(B, dtype=float)
    if B_mat.ndim == 1:
        B_mat = B_mat[:, None]

    n = A_mat.shape[0]
    blocks = [B_mat]
    A_power = np.eye(n)
    for _ in range(1, n):
        A_power = A_power @ A_mat
        blocks.append(A_power @ B_mat)
    return np.concatenate(blocks, axis=1)


def observability_matrix(A: np.ndarray, C: np.ndarray) -> np.ndarray:
    """Build observability matrix [C; CA; CA^2; ...]."""

    A_mat = np.asarray(A, dtype=float)
    C_mat = np.asarray(C, dtype=float)
    if C_mat.ndim == 1:
        C_mat = C_mat[None, :]

    n = A_mat.shape[0]
    blocks = [C_mat]
    A_power = np.eye(n)
    for _ in range(1, n):
        A_power = A_power @ A_mat
        blocks.append(C_mat @ A_power)
    return np.concatenate(blocks, axis=0)


def is_controllable(A: np.ndarray, B: np.ndarray, tol: float = 1e-9) -> bool:
    """Check rank condition for controllability."""

    A_mat = np.asarray(A, dtype=float)
    rank = np.linalg.matrix_rank(controllability_matrix(A_mat, B), tol=tol)
    return bool(rank == A_mat.shape[0])


def is_observable(A: np.ndarray, C: np.ndarray, tol: float = 1e-9) -> bool:
    """Check rank condition for observability."""

    A_mat = np.asarray(A, dtype=float)
    rank = np.linalg.matrix_rank(observability_matrix(A_mat, C), tol=tol)
    return bool(rank == A_mat.shape[0])
