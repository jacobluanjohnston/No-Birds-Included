# No Birds Included

Learning project: a drone sensing pipeline. Step one is a
multi-target tracker on simulated data, using Stone Soup.

## Blueprint

The full project plan is a one-sheet blueprint: [https://claude.ai/artifact/65gg5SaxF1YtS4KotAG6RJ](https://claude.ai/artifact/65gg5SaxF1YtS4KotAG6RJ).

## 1. Simulated ground truth

Four targets cross a 20 by 20 area. Each row is a different random
seed, and each column adds more random "nudge" to their speed.

![Nudge grid](docs/figures/nudge_grid.png)

## 2. Fake sensor

The fake sensor reports noisy positions (blue), misses some, and
adds false alarms (red).

![Detections](docs/figures/sensor_detections.png)

## Background: the Kalman filter

The tracker is built on the Kalman filter. [docs/kalman_filter.md](docs/kalman_filter.md)
explains how it works and derives its equations.

- Video introduction: [Why Kalman Filters Work So Well](https://www.youtube.com/watch?v=zFmO_b05jU4) by The Synthetic Mind
- Reference textbook: Bar-Shalom, Li and Kirubarajan, *Estimation with Applications to Tracking and Navigation* (Wiley, 2001)
- Original paper: Kalman, "A new approach to linear filtering and prediction problems", *Journal of Basic Engineering* (1960)