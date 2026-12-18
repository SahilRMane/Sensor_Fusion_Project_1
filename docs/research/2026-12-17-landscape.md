# Research landscape: sensor fusion and a cross-paradigm comparison on Elbo

Collected 2026-12-17 by four web-research passes. Items marked *unverified* were not confirmed at the source.

## Facts about our setup that change the plan

- Elbo has 6 arm joints + gripper (7 ST3215 servos). The SO-100/SO-101 has 5 + gripper. SO-101 sim
  environments (MuJoCo Playground `SO101PickCube`, Squint, ManiSkill3 SO100) are templates, not drop-ins.
- Elbo has not run on a real arm yet (elbo/README.md).
- ST3215 has no torque mode: modes are position, constant speed, open-loop PWM, stepper. "Present load"
  (reg 60) is PWM duty in 0.1 % units, not torque. Present current is reg 69, 6.5 mA units.
  https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation
  → MPC/LQR/MPPI must output joint-position references; the servo's internal PD is part of the plant.
- GPU: RTX 4070 Laptop, 8 GB. LeRobot installed: 0.6.1; latest is 0.7.1 (2026-12-10).
- Isaac Sim 5.1 wants ≥16 GB; NVIDIA staff advise against laptops.
  https://forums.developer.nvidia.com/t/is-8gb-vram-enough-for-basic-isaac-sim-5-1-usage/373600

## Learned policies (VRAM from the LeRobot hardware guide, batch 8, AdamW)
https://huggingface.co/docs/lerobot/main/hardware_guide

| Method | Train VRAM | On 8 GB? |
|---|---|---|
| ACT, VQ-BeT | 2–6 GB | Yes |
| Diffusion, Multitask DiT (flow matching) | 8–14 GB | Batch 2–4 (estimate) |
| SmolVLA (450M) | 10–16 GB | Frozen vision encoder, small batch (estimate) |
| π0 / π0.5, X-VLA, GR00T | 24–40 GB+ | Cloud |
| OpenVLA-OFT 7B | 16–18 GB inference | No |

- Cross-method studies on SO-101:
  - "From 12 to 200 demonstrations" (Oct 2026): π0.5 best at 12 demos; ACT overtakes at ~100 demos (37/40);
    π0.5 LoRA 4/110 vs action-expert fine-tune 130/200; trimming idle frames critical for Diffusion.
    https://arxiv.org/abs/2610.37170
  - SO-101 VLA benchmark (Jun 2026): π0.5 56 %, Wall-X 51 %, ACT 34 %, SmolVLA 33 %. https://arxiv.org/html/2606.08881v2
  - SmolVLA paper (author-run): SmolVLA 78 %, π0 62 %, ACT 48 %. https://arxiv.org/html/2506.01844v1
- V-JEPA 2-AC: ViT-g + 300M predictor, goal images only, CEM ~16 s/action on a 4090, Franka only.
  https://arxiv.org/abs/2506.09985 · V-JEPA 2.1 adds ViT-B/L encoders https://arxiv.org/abs/2603.14482 ·
  VLA-JEPA is in LeRobot https://huggingface.co/docs/lerobot/vla_jepa · No SO-10x result found.
- Sensor-input policies: NeuralActuator (force from servo telemetry on SO-101, force-aware BC 80 → 92.5 %)
  https://arxiv.org/abs/2607.11734 · SpectRobot (ACT + vibration spectrograms, SO-101, ~€100)
  https://arxiv.org/html/2609.24621 · Reactive Diffusion Policy https://github.com/xiaoxiaoxh/reactive_diffusion_policy ·
  DP3 https://github.com/YanjieZe/3D-Diffusion-Policy

## RL and model-based control
- MuJoCo Playground: SO-101 PickCube (PPO, rsl_rl), real deploy, teleop, sysid (24 params + delay).
  https://github.com/google-deepmind/mujoco_playground
- Squint (2026): visual SAC sim-to-real on SO-101, ~15 min/task on a 3090, 91 % real (73/80);
  SAC 81 %, PPO 62.5 %, BC 47.5 %. https://arxiv.org/html/2602.21203
- LeRobot HIL-SERL: real-world SAC with human interventions, EE-space actions. https://huggingface.co/docs/lerobot/hilserl
  SO-101 user reports: pick in ~40 min; sim-to-real from Isaac failed. https://trunc8.github.io/projects/hil-serl-lerobot
- FastTD3 https://arxiv.org/abs/2505.22642 · TRPO only in sb3-contrib; no recent manipulation use.
- Sampling MPC in MJX on real Franka Push-T https://arxiv.org/abs/2606.20712 ·
  MuJoCo iLQR on hardware via PD targets https://arxiv.org/abs/2503.04613 · No MPC on SO-10x found.
- Fair benchmarking: STEP sequential testing https://arxiv.org/abs/2503.10966 ·
  SO-101 Bench (sim/real rank agreement ρ = 1.0, sim overstates absolute success) https://arxiv.org/abs/2610.36420

## Agentic
- SO-101 Bench: code-writing LLM agent + learned grasp 83.2 % vs best of nine VLAs ~61 % (model names on
  the page *unverified*). https://so101-bench.github.io/
- robot_MCP for SO-100/101 (pin v0.0.1). ROS 2 MCP: https://github.com/wise-vision/ros2_mcp ·
  ROSA https://github.com/nasa-jpl/rosa · Gemini ER pointing → SO-101 https://github.com/google-gemini/robotics-pointing-sample
- No ReKep/VoxPoser port to SO-10x found.

## Sensors
- FlexiTac V2: ~$2.50/sensor, 32×12 taxels, Arduino Nano. https://flexitac.github.io/ ·
  LeFlexiTac (tactile SO-10x jaw, LeRobot stream; ACT pen-in-bag 7/30 → 23/30) https://tna001-ai.github.io/LeFlexiTac/
- AnySkin (magnetic, MIT, 100 Hz; plug insertion 1.7 → 6.7 /10) https://github.com/raunaqbhirangi/anyskin
- 9DTact (~$15, vision-based, 6D force) https://arxiv.org/abs/2308.14277v2 · GelSight Mini $499, DIGIT ~$350.
- Audio: MicCheck (pin mic in SO-101 gripper; pour 0.40 → 0.80; material ID 92.9 %) https://arxiv.org/html/2511.18299v1 ·
  ManiWAV https://maniwav.github.io
- Force: HX711 5 kg load cells ~$10. NeuralActuator (above).
- Stereo: unsynced USB stereo only approximates pairing. Fast-FoundationStereo (CVPR 2026, research licence)
  https://arxiv.org/abs/2512.11130v1 · D435 min depth ~15–30 cm; D405 for 7–50 cm.
  No head-to-head learned stereo vs D435 at 0.1–0.5 m found.
- IMU BNO085 $29.50. FuSe multisensory VLA fine-tuning https://arxiv.org/abs/2501.04693v3
- No public LeRobot-format dataset combining vision + touch + audio + force found.
- Tooling: LeRobotDataset v3; extra sensors via `observation_features` plugins
  https://huggingface.co/docs/lerobot/integrate_hardware · Foxglove in LeRobot 0.6.0 ·
  rosetta (rosbag2 → LeRobot v3; Jazzy *unverified*) https://github.com/iblnkn/rosetta

## Gaps this project can fill
1. No paper compares RL, IL, VLA and classical control on the same real task.
2. No MPC/iLQR/MPPI on an SO-10x-class arm.
3. No public vision + touch + audio + force LeRobot dataset.
4. No learned-stereo vs D435 benchmark at 0.1–0.5 m.
5. No V-JEPA 2-AC on a low-cost arm.
