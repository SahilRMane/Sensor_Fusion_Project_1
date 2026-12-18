# 01 · Workspace

The study repository holds two submodules, both forks on branch `find-and-pour`:

| Submodule | Fork | Upstream | Commit at bring-up |
|---|---|---|---|
| `elbo/` | SahilRMane/elbo | AtharvaBhorpe/elbo | 738ec32 (upstream 067cb5b + Ninja fix) |
| `elbo_lerobot/` | SahilRMane/elbo_lerobot | AtharvaBhorpe/elbo_lerobot | a2919f0 (upstream a3b6f31 + 1 fix) |

## Set up

```bash
git clone --recurse-submodules https://github.com/SahilRMane/Sensor_Fusion_Project_1.git
cd Sensor_Fusion_Project_1
pixi install
printf 'ELBO_ROS_WS=%s/elbo\n' "$PWD" > elbo_lerobot/local.env   # plus the device paths, see local.env.example
```

## Baselines (2026-12-18, no arm connected)

| Command | Result |
|---|---|
| `pixi run test-py` | 5 passed |
| `pixi run elbo test` | colcon: 6 packages, 126 tests, 0 errors, 0 failures (125 before the Ninja test) |
| `pixi run lr test` | 11 passed |

Project env: LeRobot 0.7.0, MuJoCo 3.17.0, OpenCV 4.13.0, Python 3.12, ROS 2 Jazzy (robostack).

## Pass-through tasks

`pixi run elbo <task>` and `pixi run lr <task>` run a submodule's own task in its own environment, through
`scripts/in-submodule`. A plain nested `pixi run` keeps this project's activation, and two environments mix.
The script removes that activation first:
- this env's entries in PATH, PYTHONPATH and the ROS, CMake, library and XDG path variables, keeping the
  entries you had before activation;
- this env's ROS and CMake settings.

It keeps ELBO_ROS_WS on purpose. See [week-01 learning notes](../learning/week-01.md), errors 3–5.

## Fixes made during bring-up

- **Project `pixi.toml`:**
  - `opencv <4.14` pinned on the conda side. LeRobot 0.7.0 needs `opencv-python-headless <4.14`, and the robostack solve otherwise picks 5.0.
  - `foxglove-sdk` added, because the plugin's `twin.py` imports it without declaring it.
- **`elbo_lerobot` fork (a2919f0):**
  - `ELBO_ROS_WS` is now set in `local.env`. Before, pixi applied `[activation.env]` after the scripts, so `local.env` could not override it.
  - `evdev` now comes prebuilt from conda-forge, so it no longer needs a C compiler.
