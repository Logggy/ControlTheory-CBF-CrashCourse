from __future__ import annotations

import pytest

cvxpy = pytest.importorskip("cvxpy")

from cbf_course import CLFCBFConfig, ConstraintBounds, solve_clf_cbf_qp


def test_clf_cbf_qp_returns_bounded_solution() -> None:
    cfg = CLFCBFConfig(
        gamma=2.0,
        c_clf=1.0,
        p_relax=20.0,
        bounds=ConstraintBounds(u_min=-1.0, u_max=1.0),
    )

    out = solve_clf_cbf_qp(
        u_nom=-0.2,
        x=0.3,
        clf_terms={"V": 0.2, "LfV": 0.0, "LgV": -0.5},
        cbf_terms={"h": 0.3, "Lfh": 0.0, "Lgh": 1.0},
        cfg=cfg,
    )

    assert out["feasible"] is True
    assert out["fallback_used"] is False
    assert cfg.bounds.u_min <= float(out["u"]) <= cfg.bounds.u_max


def test_clf_cbf_qp_flags_infeasible_cbf_bounds() -> None:
    cfg = CLFCBFConfig(
        gamma=1.0,
        c_clf=1.0,
        p_relax=10.0,
        bounds=ConstraintBounds(u_min=-1.0, u_max=0.2),
    )

    out = solve_clf_cbf_qp(
        u_nom=0.0,
        x=-1.0,
        clf_terms={"V": 0.5, "LfV": 0.0, "LgV": 1.0},
        cbf_terms={"h": -1.0, "Lfh": 0.0, "Lgh": 1.0},
        cfg=cfg,
    )

    assert out["feasible"] is False
    assert out["fallback_used"] is True
    assert out["status"] == "infeasible_cbf_bounds"
