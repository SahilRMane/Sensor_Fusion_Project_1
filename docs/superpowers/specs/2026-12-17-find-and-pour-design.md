# Find and Pour: a multisensory, cross-paradigm manipulation study on Elbo

Status: draft for review, 2026-12-17. Decisions come from the grilling session of the same date.
Sensor kit revised on 2026-12-18 after a compatibility and necessity check (see "Settled after review").
Research and sources: [../../research/2026-12-17-landscape.md](../../research/2026-12-17-landscape.md).

## Intent

Build one manipulation task on the Elbo arm. Record a multisensory teleoperation dataset for it. Use the
task to compare control paradigms fairly: classical, RL, imitation, VLA, agentic and world model.
The study must show *where* each method fails, how it recovers, and which method to reuse for similar
tasks. Each phase must also teach the owner to apply and debug the method in it.

## Goals

1. A reproducible Elbo rig. It has calibrated motors, calibrated cameras (intrinsics and extrinsics) and
   sensor mounts. A `hardware/` guide lets another person rebuild it.
2. The "Find and pour" task at difficulty levels L1–L4, with automatic scoring.
3. A public LeRobot v3 dataset with vision, depth, audio, contact vibration, scale and servo
   effort, plus failure labels. It credits the owner as collector and curator.
4. A fair comparison of the core roster under one evaluation protocol, with confidence intervals.
5. A learning note at the end of every phase: what was built, why, and what broke and how it was found.

## Non-goals

- No liquids. Rice only, so that nothing spills onto the electronics.
- No new arm hardware beyond sensor and camera mounts. The gripper stays the same.
- No torque control: the ST3215 has no torque mode. Every controller commands joint positions.
- No claim about other robots. Results apply to Elbo and this task.

## Anti-goals

- Comparisons with unequal information. Every method gets the same target weight and the same sensors,
  except where a sensor ablation is the point of the experiment.
- Real motion without the safety limits in "Safety".
- A dataset that someone cannot rebuild from the repository and the guide.

## The task

Three identical opaque cups: a light 3D-printed or paper cup, outer diameter ≤ 45 mm (the jaws open
≈ 51 mm), loaded mass ≤ 150 g. One cup holds rice. The others hold cotton or are empty. There is a bowl on
a load-cell scale. Everything is within 25 cm of `base_link`, because the shoulder already holds
≈ 1.35 N·m of its 2.94 N·m stall torque with the arm stretched out.

Instruction: "pour <N> g of rice into the bowl." The robot must:

1. Identify the rice cup. It lifts and shakes each candidate, using contact vibration (piezo), sound
   (microphone) and effort (weight).
2. Grasp it. The gripper servo confirms the grasp: the jaw stops at the cup's width and stalls there.
3. Carry it upright to the bowl and avoid the obstacle.
4. Pour until the scale reads the target.
5. Put the cup back.

| Level | Content |
|---|---|
| L1 | One known cup, no obstacle, target from the training range (20–40 g) |
| L2 | Three identical cups; identify the rice cup by shaking |
| L3 | L2 + a tall obstacle at one of 5 grid positions between the cups and the bowl; keep the cup upright during transport |
| L4 | L3 + one disturbance per trial (an obstacle added mid-trial, or the cup moved 3–5 cm after identification) + a target outside the training range (10–15 g or 45–50 g) |
| Stretch | Split pour: "20 g into bowl A, 10 g into bowl B" (second scale) |

If time remains after the core roster and the stretch goals, add tasks or improve the current ones.

### Scoring

The operator measures these after every trial:
- **Pour error**: |bowl grams − target|. **Pour success**: error ≤ 2 g.
- **Spill**: rice outside cup and bowl, swept up and weighed. Mass balance: cup start = cup end + bowl + spill.
- **Collision**: contact with the obstacle (D435 detects that it moved, or a servo effort spike), or contact with the table.
- **Trial success**: pour success, spill ≤ 1 g, no collision, the correct cup, within 120 s.
- Per stage: identified, grasped, transported, poured, returned.
- Time to completion. For learned and agentic methods, also inference latency.

## Hardware

### Robot

The Elbo follower and an identical leader, with 6 arm joints and a gripper on Feetech ST3215 servos
(IDs 1–7). ROS 2 Jazzy, MoveIt 2, Pick IK, MoveIt Servo, from the `elbo` workspace. Teleoperation,
recording and replay use the `elbo_lerobot` workspace.

These are the **same physical arms** the owner's friend (the Elbo author) uses:
- They are already calibrated. The study never recalibrates them, because that would change their zero
  positions and invalidate the friend's datasets. The calibration files come from the friend's machine,
  since both repositories keep them out of Git.
- Only one laptop is connected to an arm at a time.
- Any recalibration is agreed between the two of them first.

### Cameras

| Camera | Mount | Use |
|---|---|---|
| Intel RealSense D435 | Fixed, scene, looking down at about 45° | Scene RGB-D; obstacle and cup poses for the MoveIt planning scene |
| 2× Innomaker U20CAM-720P (most likely rolling shutter, no hardware sync) | Wrist, as a stereo pair. One is the existing gripper camera | Wrist views. Stereo depth only when the wrist is still. An offline benchmark of learned stereo against the D435 at 0.1–0.5 m |

Three cameras in total. The D435 is the only scene camera.

### Sensor kit (≈ €27 core, prices of 2026-12-18)

| Part | Location | Bus | Rate | Signal |
|---|---|---|---|---|
| ESP32-S3 Zero | Wrist mount | USB-CDC to laptop | — | Hub and clock for the wrist sensors |
| Piezo contact disc | Jaw | ADC1, continuous mode | 16 kHz | Shake signature (main identification cue), contact events, pour vibration |
| INMP441 I2S MEMS mic | Wrist mount, port toward the jaws | I2S (32-bit slots) | 16 kHz | Backup identification cue: shake sound, pour flow |
| HX711 + 1 kg load cell | Under the bowl | Arduino UNO R4 Minima (owned) over USB | 80 Hz | Pour feedback and score |
| Servo present position, load, current | All joints | Feetech bus | 30 Hz | Proprioception, weight estimate (NeuralActuator-style), grasp confirmation and cup loss (gripper servo) |

- **Piezo rate.** The sources for a shake cue sampled at 16–20 kHz or more, and found 0–1 kHz the worst band
  on a hobby-servo arm. A 2 kHz rate would record only that band.
- **HX711.** Set the board to 80 samples/s (most ship at 10). Check that E− is tied to ground. On the UNO R4,
  use a library with a clock delay for fast processors.
- **D435.** On a USB 3 port. Depth error is up to 2% of distance, about 12–16 mm at 0.6–0.8 m.
- **Grasp confirmation.** A low torque limit on the gripper servo, so a light cup is not crushed. The jaw's
  stop position is the main signal; load and current confirm it.

Extras kept for later: a second HX711 and load cell (split pour), an INA219 on the servo supply,
a spare INMP441 and piezo discs. The Raspberry Pi 4 is a spare.

Not used in this study (removed on 2026-12-18; see "Settled after review"): the IMU, the Velostat touch
pad, the ToF distance sensor (VL53L0X and VL53L1X) and the UGREEN scene webcam.

## Software architecture

The study code lives in a new git repository, `SahilRMane/Sensor_Fusion_Project_1`. It has two
submodules, each pinned to an exact commit of the owner's fork:

| Submodule | Fork of | Holds | Study changes |
|---|---|---|---|
| `elbo` | `AtharvaBhorpe/elbo` | URDF, MoveIt, ROS hardware, calibrator, follower calibration (`config/hardware`) | Ninja build fix, second wrist camera frame |
| `elbo_lerobot` | `AtharvaBhorpe/elbo_lerobot` | LeRobot `elbo_follower` / `elbo_leader`, teleop, record, replay, train, Foxglove twin | Extra cameras and sensor features in the follower plugin, side-channel hook |

- Changes useful to any Elbo user go upstream as pull requests to the friend. Study-specific changes stay
  on the forks.
- `ELBO_ROS_WS` points `elbo_lerobot` at the `elbo` submodule.
- Everything else for the task lives in the project repository.

**Recording architecture:**
- **Training data.** It is written LeRobot-native by `lerobot-record` through the extended `elbo_follower`
  plugin. The plugin reads the extra cameras and the sensor bridges, so training and rollout share one
  observation path and no conversion step exists.
- **High-rate data.** The bridges also write full-rate streams to one MCAP file per episode, with host
  timestamps: audio 16 kHz, piezo 16 kHz, scale 80 Hz.
- **Inspection.** Foxglove shows both, live through the twin layout and recorded through the MCAP files.
- **ROS.** ROS runs MoveIt, the D435 planning scene, the classical controller and the agent's skills. ROS
  and LeRobot never hold the follower's port at the same time.

| Unit | Responsibility |
|---|---|
| `firmware/wrist_esp32` | Sample wrist sensors. Send timestamped binary packets over USB |
| `firmware/scale_uno` | Sample the HX711. Send timestamped readings |
| `fp_sensors` (Python) | Serial bridges for the ESP32 and the UNO. Clock-offset estimation (MCU to host). The latest-value API for the LeRobot plugin, an MCAP writer for the side channel, an optional ROS 2 publisher |
| `fp_calibration` | Intrinsic, stereo and hand-eye (wrist cameras to `tool0`) calibration; eye-to-hand (D435 to `base_link`). Reports |
| `fp_perception` | Cup, bowl and obstacle detection from the D435. Updates the planning scene. Stereo depth module |
| `fp_skills` | Skills on MoveIt and Servo with safety limits: `shake(cup)`, `grasp(cup)`, `transport(to)`, `pour(target_g)`, `place(cup)`, `read_sensors()` |
| `fp_detector` | Shared failure predicates. Passive: they only log |
| `fp_supervisor` | Wraps any policy. Calls the detector. Moves to a safe pose and retries (≤ 2) |
| `fp_record` | Wraps `lerobot-record`: starts and stops the MCAP side channel per episode, writes episode metadata (level, seed, score sheet) |
| `fp_sim` | MuJoCo scene: Elbo, cups with particle rice, bowl with simulated scale, obstacle. Sysid |
| `fp_methods/*` | One folder per method: training config, inference adapter to a common `Policy` interface |
| `fp_eval` | Trial runner: seed list, levels, splits, injected failures, scoring sheets, statistics |
| `hardware/` | BOM with links and prices, wiring diagrams, STL/CAD, assembly guide with photos |
| `docs/learning/` | One learning note per phase |

### Time synchronization

- The host clock is the reference.
- Each MCU stamps samples with its microsecond counter. The bridge estimates offset and drift from
  periodic ping–pong exchanges (Cristian's algorithm with a linear drift fit).
- Cameras are stamped on the host at capture.
- Raw streams go to the per-episode MCAP side channel at their native rates. At each 30 Hz record step,
  the plugin takes from the bridges:
  - the latest sample of low-rate streams;
  - a window (the last 33 ms) for the audio and the piezo.
- Each LeRobot frame stores the host time of its step. Frames and MCAP data can then be joined offline.
- **Validation: tap test.** Strike the jaw in view of the cameras. The mic and piezo events must align
  within 5 ms of each other, and within one frame (33 ms) of the camera event and of the gripper-load spike.

### Dataset schema (LeRobot v3, 30 Hz)

| Key | Shape | Content |
|---|---|---|
| `action` | 7 | Leader joint positions, `<joint>.pos` in the `elbo_lerobot` convention: degrees for the arm joints, 0–100 for the gripper |
| `observation.state` | 7 | Follower joint positions, same convention |
| `observation.effort` | 14 | Servo load and current per joint |
| `observation.images.wrist_left` / `wrist_right` / `scene_rgb` | video | RGB |
| `observation.depth.scene` | video (16-bit) | D435 depth |
| `observation.audio.wrist` | 533 | INMP441 samples in the frame window |
| `observation.piezo` | 533 | Piezo samples in the frame window (16 kHz) |
| `observation.scale_grams` | 1 | Bowl weight |
| `observation.target_grams` | 1 | Task target |
| `task` | text | "pour N g of rice into the bowl" |

Per-episode metadata: level, split, seed, cup contents and positions, obstacle position, disturbance,
`is_recovery_demo`, detector events with timestamps, operator score sheet, and the agent transcript for
agentic runs. The per-episode MCAP files are a separate download. Licence: CC-BY-4.0. The card names Hugging Face user
Sah1lMane as collector and curator, and the dataset is published under that account.

## Methods

All methods use the same `Policy` interface and the same safety layer.
- Methods without language get `target_grams` and `scale_grams` in their state.
- VLAs and the agent get the target as text; VLAs also get `scale_grams` in their state.

| Family | Core | Second / stretch |
|---|---|---|
| Imitation | ACT | Multitask DiT (flow matching) |
| VLA | SmolVLA (fine-tuned on the laptop, frozen vision encoder) | π0.5 (action expert fine-tuned on Brev) |
| Classical | State machine on MoveIt with perception, hand-made shake features, PI/LQR weight-feedback pour | MPPI (sampling MPC) on a MuJoCo model, sending joint-position targets |
| RL | PPO, FastTD3, TRPO in `fp_sim` (state observations; content identified from the effort-based weight). The best one is transferred to the real arm | Real-arm RL: HIL-SERL or TD-MPC2. **Core**, chosen at the week-4 review |
| Agentic | Claude via headless `claude -p` (subscription; model pinned), skills as MCP tools, sensor checks. API backend for people who reproduce the study | A VLM spatial planner (Gemini-ER pointing or ReKep-style constraints). **Stretch** |
| World model | V-JEPA 2.1-AC, VLA-JEPA, or a LeRobot world-action model (LaWAM / LongWAM / Cosmos3). **Core**, chosen at the week-4 review | — |

**Roster review (end of week 4):** re-scan recent papers and LeRobot releases. Pick the world-model and
real-arm RL methods. Swap any method that a clearly better or newer one has made obsolete.

Ablations, if time allows, cheapest first:
- ACT data efficiency at 30, 60 and 120 demos.
- ACT sensor ablation: remove the piezo, the microphone, effort, the scale reading, or one wrist camera,
  one at a time. The piezo-only against microphone-only pair shows which identification cue to keep.
- PPO against TRPO in simulation.
- Local LLM against Claude for the agent.

## Demonstrations

About 120 teleoperated demos with the leader arm:
- 30 at L1–L2.
- 60 at L3 across the obstacle grid.
- 30 with L4-style disturbances.
- About 20 of the 120 include a deliberate fumble and its recovery.

All learned methods train on this exact set. Trim idle frames at the start and end of each demo, because
Diffusion and DiT are sensitive to them.

## Evaluation protocol

- **Splits:**
  - *seen:* positions and targets from training;
  - *unseen:* new cup positions, new obstacle positions, targets outside the training range.
- **Seed list:** one list fixes cup contents, positions, obstacle position, target and disturbance timing.
  Every method runs the same list in the same order.
- **Conditions per method:**
  1. *Natural:* 20 trials per level per split, no intervention. The passive detector labels events.
  2. *Injected, intrinsic:* 10 trials. A scripted disturbance at a fixed moment (cup pulled out of the
     gripper 1 s into transport, or the cup nudged during approach). No supervisor.
  3. *Injected, supervised:* the same 10 seeds with `fp_supervisor` (≤ 2 retries).
- **Metrics:**
  - success per level and stage, pour error, spill, collisions, time;
  - recovery rate: the task completes within 20 s after a detected failure;
  - supervisor gain: condition 3 minus condition 2;
  - training compute (GPU-hours) and inference latency.
- **Statistics:** Wilson 95% intervals on rates, bootstrap intervals on pour error. A STEP-style sequential
  test when two methods are close.

### Analysis metrics computed from recorded data

These need no extra trials. They come from the recorded streams, the detector log, the seed list and the
score sheet. `fp_eval/analysis` computes them all for every trial and aggregates them per method, level
and split.

| Group | Metric | Source |
|---|---|---|
| Pour quality | Signed pour error and bias (tendency to over- or under-pour), RMSE, error against target (slope, R² of the achieved-vs-commanded line) | Scale, target |
| | Pour rate profile (g/s), number of pour pulses, overshoot, settling time, pour duration | Scale at 80 Hz |
| Motion quality | Joint and Cartesian path length, peak and mean joint speed, smoothness (SPARC and log dimensionless jerk), idle time | Joint states, FK |
| | Maximum cup tilt during transport (upright-carry quality) | FK |
| Safety margin | Minimum clearance to the obstacle, near misses (< 20 mm), effort peaks, servo temperature rise | FK + obstacle pose, effort, servo temperature |
| Effort and energy | Integrated absolute servo current (energy proxy), peak load per joint | Servo current and load |
| Identification | Accuracy and confusion matrix, shakes per decision, time to identify | Metadata, skill log |
| Grasp | First-try grasp success, attempts per grasp, cup losses per trial | Gripper position, load and current, detector |
| Recovery | Detection latency (failure → first corrective motion), time to recover, recovery success by failure type | Detector log, joint states |
| Failure taxonomy | Stage funnel (identified → grasped → transported → poured → returned), failure-mode share per method | Score sheet, detector |
| Generalization | Gap between seen and unseen splits, success heatmap by obstacle position, error by target weight | Seed list, results |
| Consistency | Standard deviation across trials of completion time and pour error | Results |
| Sensor value | Which sensor fires first for each contact or failure event, and its lead time over the others | Synchronized streams, detector |
| | Success drop per removed modality (from the ablation runs) | Ablation results |
| Compute | Training GPU-hours, inference latency p50/p95, achieved control rate and jitter | Training logs, rollout timestamps |
| | Agent: turns, tool calls, tokens and thinking time per trial | Agent transcript |
| Sim-to-real | Sim success against real success, Spearman rank correlation across RL methods and checkpoints | `fp_sim` and real results |
| Data efficiency | Success against demo count (30, 60, 120) | ACT ablation |
| Dataset quality | Measured clock offset and jitter per sensor, dropped-frame rate, episode-length distribution | Sync logs, bags |

Pairwise method comparisons report effect sizes (Cohen's h for rates, Cliff's delta for pour error) and use
Holm–Bonferroni correction across all pairs. One summary table ranks methods on each metric group, so a
reader can choose a method by what they care about (accuracy, safety, speed, compute) rather than by a
single number.

### Shared failure detector predicates

Thresholds are tuned on demos and then frozen before any evaluation.

| Event | Predicate |
|---|---|
| `grasp_miss` | 0.5 s after closing, the jaw is past the cup-width stop position − margin (it met nothing), or the gripper load is < T_hold |
| `slip` | During transport, the jaw moves closed past the held position − margin, or the gripper load falls below T_hold for 0.2 s. This detects a lost cup, not the start of a slide |
| `wrong_cup` | The weight estimated from effort, or the shake class, does not match rice |
| `collision` | The obstacle pose changes > 10 mm, or a joint effort spike > its threshold outside contact phases |
| `over_pour` | Scale > target + 2 g |
| `timeout` | > 120 s |

## Safety

- Joint limits are from `elbo` calibration. Do not widen them.
- Workspace box: within 25 cm of `base_link`, above the table plane + 1 cm.
- Joint speed cap: 1 rad/s for learned and agentic methods. Smaller action steps (≤ 0.05 rad per step at 30 Hz) for RL.
- Skills, not policies, own the limits. The agent never sends raw joint commands.
- An e-stop on the servo power line within reach. A servo torque limit in EEPROM.
- Only the Elbo arm may be connected when a real task starts (see the `elbo` README).

## Calibration targets

- Motor calibration: reuse the friend's calibration files; no recalibration. Verify without writing to the
  motors: read-only RViz and the Foxglove twin must follow every joint by hand. With leader and follower
  in the same pose, the two models must overlap.
- Intrinsics: reprojection RMS < 0.5 px for every camera. D435: check the factory intrinsics against a ChArUco board.
- Stereo extrinsics between the U20CAMs: RMS < 0.5 px. Rectification checked on a ruler.
- Hand-eye (wrist cameras to `tool0`) and eye-to-hand (D435 to `base_link`): position error
  < 5 mm. Check it by touching 5 known board points with the tool tip.

## Schedule (8 weeks × 25 h; pull the next week forward when a week finishes early)

| Week | Deliverable |
|---|---|
| 1 | Pixi setup, project repo with both submodules, calibration files installed and verified read-only, teleop through `elbo_lerobot`, camera intrinsics and extrinsics, `hardware/` start |
| 2 | Firmware, `fp_sensors`, the two sensor bench tests (piezo on the ADC, cup weight from servo load), time sync passes the tap test, mounts printed, recording to LeRobot v3, Foxglove view |
| 3 | Task rig and scale, scoring sheet, 120 demos, `fp_sim` scene and sysid |
| 4 | ACT, DiT, SmolVLA trained; π0.5 on Brev; PPO, FastTD3, TRPO in simulation; **roster review** |
| 5 | Classical controller and MPPI, `fp_detector`, `fp_supervisor`, sim-to-real of the best RL policy, real-arm RL |
| 6 | Agentic method, world-model method, ablations |
| 7 | Evaluation runs. Agent runs are spread over days because of subscription usage limits |
| 8 | Stretch goals or buffer, analysis, dataset release, write-up |

## Risks

| Risk | Mitigation |
|---|---|
| The arm misbehaves on first motion (never run on hardware) | Read-only check first, low speed scales, week 1 has slack |
| Particle-rice simulation is slow or unlike reality, which weakens RL and MPPI | Coarse spheres (3–4 mm), sysid on real pours, report the sim-to-real gap as a result |
| Unsynced rolling-shutter stereo gives poor depth | Stereo is used only while the wrist is still. The D435 is the primary depth source |
| π0.5 does not fit the Brev budget | Fall back to X-VLA or EVO-1 for the second VLA slot |
| Subscription usage limits stall agent evaluation | Spread runs across days. Rate-limit back-off in the runner |
| The LeRobot version differs from the friend's robot | Same split as the friend: calibrator in the `elbo` env (0.6.1), everything else 0.7.0 |
| The arms are shared with the friend | One laptop at a time; no recalibration without agreement; follower calibration files kept identical on both laptops |
| The ESP32's 12-bit ADC is too noisy for the piezo (untested) | Bench test in week 2, before the mount is final: tap and shake recordings, noise floor. Fallback 1: a small amplifier beside the disc. Fallback 2: the microphone becomes the identification cue |
| Servo load cannot tell a rice cup from an empty one (untested on ST3215; the cited result is from another servo) | Weigh test in week 2: hold 0, 50, 100, 150 g and compare load and current. If it fails, the RL methods get the shake class from the piezo classifier as their content input |
| Payload or torque limits with sensors on the wrist | Weigh the wrist module. Keep the loaded cup ≤ 150 g. Check servo temperature during long sessions |

## Settled after review

- LeRobot **0.7.0** for everything except the calibrator. The calibrator runs in the `elbo` environment on
  0.6.1, as on the friend's setup, which has run on these arms. Porting the calibrator to `SerialMotorsBus`
  is an optional upstream improvement, not study work.
- Build on the friend's `elbo_lerobot` (2026-12-18). Forks: `SahilRMane/elbo`, `SahilRMane/elbo_lerobot`.
- Recording is LeRobot-native, with a per-episode MCAP side channel (2026-12-18).
- The arms are the friend's, already calibrated. No recalibration.
- Dataset attribution: collected and curated by Hugging Face user
  [Sah1lMane](https://huggingface.co/Sah1lMane). The dataset is published under that account.

- Sensor kit after the compatibility and necessity check (2026-12-18, owner's decisions):
  - the piezo is sampled at 16 kHz, not 2 kHz;
  - the microphone stays as the backup identification cue;
  - the IMU, the Velostat pad and the ToF sensor are dropped. The gripper servo's stop position and load
    confirm the grasp and detect a lost cup. Joint encoders give tilt;
  - both wrist cameras stay, for stereo;
  - the scene webcam is dropped. The D435 is the only scene camera, so the study has three cameras.
  - Evidence and reasons: the doc "Find and pour: what each sensor does", section "Compatibility and
    necessity check" (https://claude.ai/artifact/Y38xtvBpmz6tLA7vgRBAgx).

## Open items

- Two bench tests decide fallbacks (see "Risks"): the piezo on the ESP32 ADC, and cup weight from servo load.
