"""Course package exports for controls and CBF lessons."""

from .cbf import cbf_condition_value, cbf_filter_1d, lie_derivatives_h
from .controllers import (
    kalman_scalar_update,
    luenberger_observer_step,
    nominal_lqr,
    nominal_pid,
)
from .dynamics import double_integrator_dynamics, linear_dynamics, single_integrator_dynamics
from .linear_systems import (
    controllability_matrix,
    is_controllable,
    is_observable,
    observability_matrix,
)
from .metrics import (
    count_infeasible_steps,
    discrete_safety_margin_warning,
    min_barrier_margin,
    rms_tracking_error,
)
from .plotting import apply_mlds_style, plot_error_trend, plot_state_and_control
from .qp import solve_clf_cbf_qp
from .simulate import save_simulation_csv, simulate_closed_loop
from .types import CBFConfig, CLFCBFConfig, ConstraintBounds, SimConfig

__all__ = [
    "CBFConfig",
    "CLFCBFConfig",
    "ConstraintBounds",
    "SimConfig",
    "apply_mlds_style",
    "cbf_condition_value",
    "controllability_matrix",
    "cbf_filter_1d",
    "count_infeasible_steps",
    "discrete_safety_margin_warning",
    "double_integrator_dynamics",
    "is_controllable",
    "is_observable",
    "kalman_scalar_update",
    "lie_derivatives_h",
    "linear_dynamics",
    "luenberger_observer_step",
    "min_barrier_margin",
    "nominal_lqr",
    "observability_matrix",
    "nominal_pid",
    "plot_error_trend",
    "plot_state_and_control",
    "rms_tracking_error",
    "save_simulation_csv",
    "simulate_closed_loop",
    "single_integrator_dynamics",
    "solve_clf_cbf_qp",
]
