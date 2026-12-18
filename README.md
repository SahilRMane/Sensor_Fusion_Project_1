# Find and pour

A multimodal sensor-fusion manipulation study on the Elbo 6-DOF arm. The robot finds the rice cup by shaking,
grasps it (the gripper servo confirms the hold), carries it upright around an obstacle and pours to a target weight on a
scale. The same task is solved by two methods from each family (RL, MPC/LQR, imitation, VLA, world model,
agentic) and compared on a shared evaluation protocol. The recorded dataset is published on the Hugging Face Hub.

Design: [docs/superpowers/specs/2026-12-17-find-and-pour-design.md](docs/superpowers/specs/2026-12-17-find-and-pour-design.md)

## Hardware

- Elbo follower and leader arms (7× Feetech ST3215 each, IDs 1–7)
- Three cameras: a wrist stereo pair (2× Innomaker U20CAM-720P) and an Intel RealSense D435 on the scene
- Sensor kit: piezo contact disc on a jaw, MEMS microphone, load-cell scale, servo load and current (see the spec)

## Setup

```bash
git clone --recurse-submodules https://github.com/SahilRMane/Sensor_Fusion_Project_1.git
cd Sensor_Fusion_Project_1
pixi install
pixi run test-py          # project smoke tests
pixi run elbo test        # Elbo ROS workspace: build and test
pixi run lr test          # elbo_lerobot: plugin and calibration maths
```

Each submodule keeps its own pixi environment:

| Folder | Environment | Used for |
|---|---|---|
| `elbo/` | ROS 2 Jazzy, LeRobot 0.6.1 | URDF, MoveIt, the calibrator, follower calibration files |
| `elbo_lerobot/` | LeRobot 0.7.0 | teleoperate, record, train, roll out |
| project root | ROS 2 Jazzy + LeRobot 0.7.0 | the study's own packages (`src/`) |

The arms' calibration files are machine-specific and are never committed. Copy them into
`elbo/config/hardware/` and `elbo_lerobot/calibration/`, then set the device paths in
`elbo_lerobot/local.env` (see `local.env.example`), including
`ELBO_ROS_WS=<absolute path to this repo>/elbo`.

## Bring-up

Step-by-step notes live in [docs/bringup/](docs/bringup/), and what went wrong and how it was debugged in
[docs/learning/](docs/learning/).

## Status

Plan 1 (bring-up and calibration) in progress.

## Credits

- [Elbo](https://github.com/AtharvaBhorpe/elbo) and [elbo_lerobot](https://github.com/AtharvaBhorpe/elbo_lerobot)
  by AtharvaBhorpe: the arm, its ROS workspace and its LeRobot integration.
- NormaCore, for the Elbo arm design.
- [LeRobot](https://github.com/huggingface/lerobot) by Hugging Face.

Dataset collected and curated by [Sah1lMane](https://huggingface.co/Sah1lMane) ([SahilRMane](https://github.com/SahilRMane) on GitHub), CC-BY-4.0.
Code under Apache-2.0.
