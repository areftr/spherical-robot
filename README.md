# spherical-robot

Spherical robot dynamical modeling, tracking controllers, and ODE / Simscape simulation scenarios (`python/sphrrbt/`), together with standalone MATLAB/Simulink models (`matlab/`).

## Requirements

- Python >= 3.10 (Python 3.10 required if using MATLAB R2024a Simscape mode)
- PyPI packages:
  - `numpy`, `scipy`, `matplotlib`, `beartype`, `torch`
  - Optional (for Jupyter notebooks with `%matplotlib widget`): `ipykernel`, `ipympl`
- Repository dependencies:
  - [`areftr/sciutils`](https://github.com/areftr/sciutils)
  - [`areftr/pymatlabutils`](https://github.com/areftr/pymatlabutils)
  - [`areftr/dynsysutils`](https://github.com/areftr/dynsysutils)

## Setup (ODE Mode)

1. Create and activate a Python 3.10 virtual environment:
   ```bash
   python3.10 -m venv .venv
   source .venv/bin/activate
   ```
2. Install PyPI dependencies and the three utility packages:
   ```bash
   pip install numpy scipy matplotlib beartype torch ipykernel ipympl
   pip install git+https://github.com/areftr/sciutils.git
   pip install git+https://github.com/areftr/pymatlabutils.git
   pip install git+https://github.com/areftr/dynsysutils.git
   ```
3. Clone this repository and add its `python/` directory to `PYTHONPATH`:
   ```bash
   git clone https://github.com/areftr/spherical-robot.git
   export PYTHONPATH="$(pwd)/spherical-robot/python:${PYTHONPATH}"
   ```

## Quickstart

Run the tracking test script or notebook:

```bash
python spherical-robot/python/sphrrbt/run/article1/tr_all/test.py
# or:
python spherical-robot/python/sphrrbt/check/check_ctrl_tracking/check_ctrl_tracking.py
```

Or open `python/sphrrbt/run/article1/tr_all/test.ipynb` in Jupyter / VS Code using the same virtual environment and `PYTHONPATH`.

## Optional: Simscape / MATLAB Mode

To run with `PhysicalEngineType.Simscape`:
1. Install MATLAB R2024a (with Simulink & Simscape Multibody) and `pip install "matlabengine==24.1.*"` in the Python 3.10 environment.
2. In MATLAB, share the session and configure `pyenv`:
   ```matlab
   matlab.engine.shareEngine
   pyenv(Version="/path/to/.venv/bin/python")
   ```
3. Select `PhysicalEngineType.Simscape` in `test.py` or `test.ipynb`.
