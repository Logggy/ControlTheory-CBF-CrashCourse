# Control Theory to CBF Crash Course

A compact research-lab crash course that starts from controls fundamentals and culminates in implementable Control Barrier Function (CBF) safety filtering and CLF-CBF-QP design.

## Audience and Timing

- Audience: research lab cohort
- Delivery target: 1 day total (2 sessions x 2 hours)
- Chapter granularity: 12 micro-chapters (~15-30 min each)

## Course Structure

Each chapter has:

- `notebooks/chXX_*.ipynb`: runnable, code-backed lesson
- `deep-dives/chXX_*.md`: deeper derivations, proof sketches, assumptions, and pitfalls

The notebooks use shared course code in `src/cbf_course`.

## Setup

```bash
cd /Users/loggy/UMD-ENAE-MLDS/ControlTheory-CBF-CrashCourse
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Run Tests

```bash
cd /Users/loggy/UMD-ENAE-MLDS/ControlTheory-CBF-CrashCourse
python -m pytest -q
```

## Generate Reference Artifacts

```bash
cd /Users/loggy/UMD-ENAE-MLDS/ControlTheory-CBF-CrashCourse
PYTHONPATH=src python -m cbf_course.generate_artifacts
```

This writes deterministic example data to `outputs/data/` and plots to `outputs/plots/`.

## Package API (Core)

- `SimConfig`, `ConstraintBounds`, `CBFConfig`, `CLFCBFConfig`
- `simulate_closed_loop(...)`
- `nominal_pid(...)`, `nominal_lqr(...)`
- `lie_derivatives_h(...)`, `cbf_filter_1d(...)`
- `solve_clf_cbf_qp(...)`

## Notes and Change Logs

Per-wave documentation is tracked in:

- `notes/changes/`

Each note includes purpose, edits, tradeoffs, validation evidence, and follow-ups.
