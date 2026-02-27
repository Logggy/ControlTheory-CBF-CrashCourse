"""Generate deterministic reference data and plots for the crash course."""

from __future__ import annotations

from pathlib import Path

from .cbf import cbf_filter_1d
from .controllers import nominal_pid
from .metrics import rms_tracking_error
from .plotting import plot_error_trend, plot_state_and_control
from .simulate import save_simulation_csv, simulate_closed_loop
from .types import CBFConfig, ConstraintBounds, SimConfig


def _run_nominal_and_cbf_case(root: Path) -> None:
    data_dir = root / "outputs" / "data"
    plot_dir = root / "outputs" / "plots"
    data_dir.mkdir(parents=True, exist_ok=True)
    plot_dir.mkdir(parents=True, exist_ok=True)

    sim_cfg = SimConfig(dt=0.02, horizon=2.0)
    cbf_cfg = CBFConfig(gamma=2.0, bounds=ConstraintBounds(u_min=-3.0, u_max=3.0))

    def controller_nominal(t: float, x):
        _ = t
        u = nominal_pid(float(x[0]), x_ref=-1.0, gains={"k_p": 2.0, "u_min": -3.0, "u_max": 3.0})
        return u

    def controller_cbf(t: float, x):
        _ = t
        u_nom = nominal_pid(float(x[0]), x_ref=-1.0, gains={"k_p": 2.0, "u_min": -3.0, "u_max": 3.0})
        u_safe = cbf_filter_1d(u_nom=u_nom, x=float(x[0]), cfg=cbf_cfg)
        return u_safe

    dynamics = lambda x, u: [u]

    nominal = simulate_closed_loop(x0=[0.2], controller=controller_nominal, dynamics=dynamics, cfg=sim_cfg)
    safe = simulate_closed_loop(x0=[0.2], controller=controller_cbf, dynamics=dynamics, cfg=sim_cfg)

    save_simulation_csv(data_dir / "ch11_nominal.csv", nominal)
    save_simulation_csv(data_dir / "ch11_cbf_safe.csv", safe)

    plot_state_and_control(
        nominal["t"],
        nominal["x"],
        nominal["u"],
        title="Nominal Controller (Unsafe Trajectory Example)",
        save_path=plot_dir / "ch11_nominal_behavior.png",
    )
    plot_state_and_control(
        safe["t"],
        safe["x"],
        safe["u"],
        title="CBF-Filtered Controller (Safety Enforced)",
        save_path=plot_dir / "ch11_cbf_behavior.png",
    )

    plot_error_trend(
        safe["t"],
        safe["x"],
        x_ref=-1.0,
        title="CBF Case: Tracking Error Trend",
        save_path=plot_dir / "ch11_cbf_error_trend.png",
    )

    summary_path = data_dir / "reference_metrics.txt"
    with summary_path.open("w", encoding="utf-8") as handle:
        handle.write(f"nominal_rms_error={rms_tracking_error(nominal['x'], -1.0):.6f}\n")
        handle.write(f"cbf_rms_error={rms_tracking_error(safe['x'], -1.0):.6f}\n")
        handle.write(f"nominal_min_x={float(min(nominal['x'])):.6f}\n")
        handle.write(f"cbf_min_x={float(min(safe['x'])):.6f}\n")


def main() -> None:
    root = Path(__file__).resolve().parents[2]
    _run_nominal_and_cbf_case(root)
    print("[OK] Generated outputs/data and outputs/plots artifacts.")


if __name__ == "__main__":
    main()
