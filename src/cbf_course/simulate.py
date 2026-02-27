"""Simulation helpers for closed-loop systems."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Callable

import numpy as np

from .types import SimConfig


def _as_state_vector(x: float | np.ndarray | list[float]) -> np.ndarray:
    return np.asarray(x, dtype=float).reshape(-1)


def _finalize_states(states: np.ndarray) -> np.ndarray:
    if states.shape[1] == 1:
        return states[:, 0]
    return states


def simulate_closed_loop(
    x0: float | np.ndarray | list[float],
    controller: Callable[[float, np.ndarray], float | tuple[float, dict]],
    dynamics: Callable[[np.ndarray, float], np.ndarray],
    cfg: SimConfig,
) -> dict[str, np.ndarray | list[dict]]:
    """Simulate x_dot = f(x, u) with a feedback controller.

    Controller contract:
    - input: (t, x)
    - output: u or (u, info_dict)
    """

    x_init = _as_state_vector(x0)
    steps = int(round(cfg.horizon / cfg.dt))

    t = np.linspace(0.0, steps * cfg.dt, steps + 1)
    states = np.zeros((steps + 1, x_init.size), dtype=float)
    controls = np.zeros(steps, dtype=float)
    infos: list[dict] = []

    states[0] = x_init

    for idx in range(steps):
        t_k = float(t[idx])
        x_k = states[idx].copy()

        control_out = controller(t_k, x_k)
        if isinstance(control_out, tuple):
            u_k, info = control_out
            info_dict = dict(info)
        else:
            u_k = control_out
            info_dict = {}

        controls[idx] = float(u_k)
        infos.append(info_dict)

        if cfg.integrator != "euler":
            raise ValueError("Only Euler integration is currently supported.")

        x_dot = np.asarray(dynamics(x_k, float(u_k)), dtype=float).reshape(-1)
        if x_dot.size != x_k.size:
            raise ValueError("dynamics output dimension must match state dimension.")

        states[idx + 1] = x_k + cfg.dt * x_dot

    return {"t": t, "x": _finalize_states(states), "u": controls, "info": infos}


def save_simulation_csv(path: str | Path, result: dict[str, np.ndarray | list[dict]]) -> None:
    """Save `simulate_closed_loop` output to CSV."""

    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)

    t = np.asarray(result["t"], dtype=float)
    x = np.asarray(result["x"], dtype=float)
    u = np.asarray(result["u"], dtype=float)

    if x.ndim == 1:
        x = x[:, None]

    header = ["t"] + [f"x{i}" for i in range(x.shape[1])] + ["u"]

    with output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for idx in range(t.size):
            u_k = u[idx] if idx < u.size else np.nan
            writer.writerow([t[idx], *x[idx].tolist(), u_k])
