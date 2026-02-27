# Setup Guide

This guide gets the crash-course project running from a fresh shell.

## 1) Open the project directory

```bash
cd /Users/loggy/UMD-ENAE-MLDS/ControlTheory-CBF-CrashCourse
```

## 2) Create and activate a virtual environment

```bash
python3 -m venv .venv
source .venv/bin/activate
```

## 3) Install dependencies

```bash
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

## 4) Verify the environment

```bash
python -m pytest -q
```

## 5) (Optional) Regenerate reference artifacts

```bash
PYTHONPATH=src python -m cbf_course.generate_artifacts
```

This writes data to `outputs/data/` and figures to `outputs/plots/`.
