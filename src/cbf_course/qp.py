"""CLF-CBF-QP solver utilities."""

from __future__ import annotations

from dataclasses import asdict, is_dataclass
from typing import Any

import numpy as np

from .types import CLFCBFConfig

try:
    import cvxpy as cp
except Exception:  # pragma: no cover - optional dependency path
    cp = None


def _extract_terms(terms: Any, required: tuple[str, ...]) -> dict[str, float]:
    if is_dataclass(terms):
        values = asdict(terms)
    elif isinstance(terms, dict):
        values = terms
    else:
        raise TypeError("Terms must be a dict or dataclass instance.")

    result: dict[str, float] = {}
    for key in required:
        if key not in values:
            raise KeyError(f"Missing required term: {key}")
        result[key] = float(values[key])
    return result


def _cbf_interval(
    Lfh: float,
    Lgh: float,
    h_val: float,
    gamma: float,
    u_min: float,
    u_max: float,
) -> tuple[float, float, bool]:
    """Return admissible [lower, upper] interval and feasibility flag."""

    rhs = -(Lfh + gamma * h_val)
    lower, upper = float(u_min), float(u_max)

    if abs(Lgh) < 1e-12:
        if rhs <= 0.0:
            return lower, upper, True
        return lower, upper, False

    bound = rhs / Lgh
    if Lgh > 0.0:
        lower = max(lower, bound)
    else:
        upper = min(upper, bound)

    return lower, upper, lower <= upper


def solve_clf_cbf_qp(
    u_nom: float,
    x: float | np.ndarray | list[float],
    clf_terms: dict[str, float] | Any,
    cbf_terms: dict[str, float] | Any,
    cfg: CLFCBFConfig,
) -> dict[str, float | bool | str]:
    """Solve scalar-input CLF-CBF-QP with deterministic fallback behavior.

    Minimize:
        (u - u_nom)^2 + p_relax * delta^2

    Subject to:
        LfV + LgV*u <= -c_clf*V + delta
        Lfh + Lgh*u + gamma*h >= 0
        u_min <= u <= u_max
        delta >= 0
    """

    _ = x
    clf = _extract_terms(clf_terms, ("V", "LfV", "LgV"))
    cbf = _extract_terms(cbf_terms, ("h", "Lfh", "Lgh"))

    lower, upper, cbf_feasible = _cbf_interval(
        Lfh=cbf["Lfh"],
        Lgh=cbf["Lgh"],
        h_val=cbf["h"],
        gamma=cfg.gamma,
        u_min=cfg.bounds.u_min,
        u_max=cfg.bounds.u_max,
    )

    if not cbf_feasible:
        u_fallback = float(np.clip(u_nom, cfg.bounds.u_min, cfg.bounds.u_max))
        return {
            "u": u_fallback,
            "delta": 0.0,
            "status": "infeasible_cbf_bounds",
            "feasible": False,
            "fallback_used": True,
            "reason": "CBF constraint conflicts with actuator bounds.",
        }

    if cp is None:
        u_fallback = float(np.clip(u_nom, lower, upper))
        return {
            "u": u_fallback,
            "delta": 0.0,
            "status": "cvxpy_unavailable",
            "feasible": True,
            "fallback_used": True,
            "reason": "cvxpy unavailable; used interval projection fallback.",
        }

    u_var = cp.Variable(name="u")
    delta_var = cp.Variable(nonneg=True, name="delta")

    constraints = [
        clf["LfV"] + clf["LgV"] * u_var <= -cfg.c_clf * clf["V"] + delta_var,
        cbf["Lfh"] + cbf["Lgh"] * u_var + cfg.gamma * cbf["h"] >= 0.0,
        u_var >= cfg.bounds.u_min,
        u_var <= cfg.bounds.u_max,
    ]

    objective = cp.Minimize((u_var - float(u_nom)) ** 2 + cfg.p_relax * delta_var**2)
    problem = cp.Problem(objective, constraints)

    try:
        problem.solve(solver=cp.OSQP, warm_start=True, verbose=False)
    except Exception as exc:  # pragma: no cover - solver failure path
        u_fallback = float(np.clip(u_nom, lower, upper))
        return {
            "u": u_fallback,
            "delta": 0.0,
            "status": "solver_error",
            "feasible": True,
            "fallback_used": True,
            "reason": str(exc),
        }

    if problem.status not in {cp.OPTIMAL, cp.OPTIMAL_INACCURATE}:
        u_fallback = float(np.clip(u_nom, lower, upper))
        return {
            "u": u_fallback,
            "delta": 0.0,
            "status": str(problem.status),
            "feasible": False,
            "fallback_used": True,
            "reason": "QP not solved to optimality; used projected fallback.",
        }

    return {
        "u": float(u_var.value),
        "delta": float(delta_var.value),
        "status": str(problem.status),
        "feasible": True,
        "fallback_used": False,
        "reason": "",
    }
