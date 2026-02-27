"""Typed configuration and constraint objects for course simulations."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class SimConfig:
    """Simulation configuration.

    Attributes
    ----------
    dt:
        Sample period in seconds.
    horizon:
        Total simulation duration in seconds.
    integrator:
        Integration method. Currently only "euler" is supported.
    """

    dt: float
    horizon: float
    integrator: str = "euler"

    def __post_init__(self) -> None:
        if self.dt <= 0.0:
            raise ValueError("dt must be positive.")
        if self.horizon <= 0.0:
            raise ValueError("horizon must be positive.")
        if self.integrator not in {"euler"}:
            raise ValueError("Unsupported integrator. Use 'euler'.")


@dataclass(frozen=True)
class ConstraintBounds:
    """Actuator limits for scalar input systems."""

    u_min: float
    u_max: float

    def __post_init__(self) -> None:
        if self.u_min > self.u_max:
            raise ValueError("u_min must be <= u_max.")


@dataclass(frozen=True)
class CBFConfig:
    """Configuration for first-order CBF safety filtering."""

    gamma: float
    bounds: ConstraintBounds

    def __post_init__(self) -> None:
        if self.gamma <= 0.0:
            raise ValueError("gamma must be positive.")


@dataclass(frozen=True)
class CLFCBFConfig:
    """Configuration for CLF-CBF-QP filtering."""

    gamma: float
    c_clf: float
    p_relax: float
    bounds: ConstraintBounds

    def __post_init__(self) -> None:
        if self.gamma <= 0.0:
            raise ValueError("gamma must be positive.")
        if self.c_clf <= 0.0:
            raise ValueError("c_clf must be positive.")
        if self.p_relax < 0.0:
            raise ValueError("p_relax must be nonnegative.")
