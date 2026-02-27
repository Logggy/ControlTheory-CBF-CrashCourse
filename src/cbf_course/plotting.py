"""Plotting helpers with MLDS visualization defaults."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def _find_mlds_style() -> Path | None:
    root = Path(__file__).resolve().parents[3]
    style_path = root / "skills" / "mlds-lab-developer" / "assets" / "mlds_lab_plot.mplstyle"
    if style_path.exists():
        return style_path
    return None


def apply_mlds_style() -> None:
    """Apply local MLDS plotting style when available."""

    style_path = _find_mlds_style()
    if style_path is not None:
        plt.style.use(str(style_path))


def plot_state_and_control(
    t: np.ndarray,
    x: np.ndarray,
    u: np.ndarray,
    title: str,
    save_path: str | Path,
) -> None:
    """Create and save a behavior plot with state and control trajectories."""

    apply_mlds_style()
    t_arr = np.asarray(t, dtype=float)
    x_arr = np.asarray(x, dtype=float)
    u_arr = np.asarray(u, dtype=float)

    fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    axes[0].plot(t_arr, x_arr, label="state")
    axes[0].set_ylabel("x")
    axes[0].set_title(title)
    axes[0].legend(loc="best")

    axes[1].plot(t_arr[:-1], u_arr, label="u", color="tab:orange")
    axes[1].set_xlabel("time [s]")
    axes[1].set_ylabel("u")
    axes[1].legend(loc="best")

    fig.tight_layout()
    out = Path(save_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=160)
    plt.close(fig)


def plot_error_trend(
    t: np.ndarray,
    x: np.ndarray,
    x_ref: float,
    title: str,
    save_path: str | Path,
) -> None:
    """Create and save absolute tracking error trend plot."""

    apply_mlds_style()
    t_arr = np.asarray(t, dtype=float)
    x_arr = np.asarray(x, dtype=float)
    err = np.abs(x_arr - float(x_ref))

    fig, ax = plt.subplots(figsize=(8, 3.5))
    ax.plot(t_arr, err, label="|x - x_ref|")
    ax.set_title(title)
    ax.set_xlabel("time [s]")
    ax.set_ylabel("abs. error")
    ax.legend(loc="best")
    fig.tight_layout()

    out = Path(save_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=160)
    plt.close(fig)
