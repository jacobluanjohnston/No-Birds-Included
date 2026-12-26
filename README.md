# No Birds Included

Learning project: a drone sensing pipeline. Step one is a
multi-target tracker on simulated data, using Stone Soup.

## Blueprint

The full project plan is a one-sheet blueprint: [https://claude.ai/artifact/65gg5SaxF1YtS4KotAG6RJ](https://claude.ai/artifact/65gg5SaxF1YtS4KotAG6RJ).

## Setup

You need Python 3.14 and git. The steps create a private Python
environment (`.venv`) inside the repo, so the project's packages don't
mix with anything else on your computer.

### macOS (Terminal)

```bash
git clone https://github.com/jacobluanjohnston/No-Birds-Included.git
cd No-Birds-Included
python3.14 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m ipykernel install --user --name no-birds --display-name "No Birds (.venv)"
```

### Windows (PowerShell)

```powershell
git clone https://github.com/jacobluanjohnston/No-Birds-Included.git
cd No-Birds-Included
py -3.14 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m ipykernel install --user --name no-birds --display-name "No Birds (.venv)"
```

If PowerShell refuses to run `Activate.ps1`, run
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once, then try again.

After activating, your prompt starts with `(.venv)`. Activate again in
every new terminal before you work on the project.

### Pick the kernel

Always run the notebooks on the **No Birds (.venv)** kernel. Other
kernels, such as "Python 3 (ipykernel)", may use a different Python that
doesn't have Stone Soup installed (`No module named 'stonesoup'`).

- **JupyterLab:** with `.venv` active, run `jupyter lab`. Open a
  notebook, then choose Kernel > Change Kernel... > **No Birds (.venv)**.
  The kernel name shows at the top right of the notebook.
- **PyCharm:** open the repo folder. In Settings > Project > Python
  Interpreter, choose Add Interpreter > Add Local Interpreter > Select
  existing, and pick `.venv/bin/python` (macOS) or
  `.venv\Scripts\python.exe` (Windows). Then open a notebook and choose
  **No Birds (.venv)** from the kernel list in the notebook toolbar.

## 1. Simulated ground truth

Four targets cross a 20 by 20 area. Each row is a different random
seed, and each column adds more random "nudge" to their speed.

![Nudge grid](docs/figures/nudge_grid.png)

## 2. Fake sensor

The fake sensor reports noisy positions (blue), misses some, and
adds false alarms (red).

![Detections](docs/figures/sensor_detections.png)

## 3. Tracker tuning

![Detections](docs/figures/tuning_grid.png)

Black lines are the true paths, blue dots are real detections, red crosses are
false alarms, and coloured lines are tracks. Colours are arbitrary.

We compared three settings:

- `missed_distance`: how far a detection can be from a track's prediction, in
  units of the track's uncertainty, before it counts as a miss.
- `min_points`: how many detections are needed to confirm a new track.
- `coast_limit`: how long a track can go without a detection (second figure below).

**Current choice: `missed_distance=2.5`, `min_points=4`.** It gives 5 tracks for
4 targets: one main track per target, plus one false track.

- `min_points=3` creates many short false tracks from chance line-ups.
- `min_points=5` gives no clear improvement on this run.

![Coast limit grid](docs/figures/coast_grid.png)

`coast_limit` is how many missed scans in a row delete a track. We keep 3 for
now. On this run, 5 let a dead track drift far from any target. 2 is still a
contender and will be compared using GOSPA over many random runs.

Known limits: one false track survives, one track wobbles near the crossing, and
this is a single simulated run. Next: test many random runs and score with GOSPA.

## Background: the Kalman filter

The tracker is built on the Kalman filter. [docs/kalman_filter.md](docs/kalman_filter.md)
explains how it works and derives its equations.

- Video introduction: [Why Kalman Filters Work So Well](https://www.youtube.com/watch?v=zFmO_b05jU4) by The Synthetic Mind
- Reference textbook: Bar-Shalom, Li and Kirubarajan, *Estimation with Applications to Tracking and Navigation* (Wiley, 2001)
- Original paper: Kalman, "A new approach to linear filtering and prediction problems", *Journal of Basic Engineering* (1960)