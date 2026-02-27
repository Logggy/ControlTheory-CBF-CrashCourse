"""Evaluation metrics for controller performance and safety."""

from __future__ import annotations

from typing import Callable

import numpy as np


def rms_tracking_error(x: np.ndarray | list[float], x_ref: float) -> float:
    """Root-mean-square tracking error."""

    x_arr = np.asarray(x, dtype=float)
    err = x_arr - float(x_ref)
    return float(np.sqrt(np.mean(err**2)))


def min_barrier_margin(
    x: np.ndarray | list[float],
    h: Callable[[float], float],
) -> float:
    """Minimum sampled barrier margin min_t h(x_t)."""

    x_arr = np.asarray(x, dtype=float).reshape(-1)
    margins = np.array([h(float(val)) for val in x_arr], dtype=float)
    return float(np.min(margins))


def count_infeasible_steps(info: list[dict]) -> int:
    """Count how often solver-reported feasibility is false."""

    return sum(1 for record in info if record.get("feasible") is False)


def discrete_safety_margin_warning(margin: float, threshold: float = 1e-3) -> bool:
    """Flag when sampled margin gets too close to violating safety."""

    return float(margin) < float(threshold)
