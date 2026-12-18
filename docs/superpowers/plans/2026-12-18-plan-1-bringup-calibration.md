# Plan 1: Bring-up and calibration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Execution:** Native (executing-plans).
- A fresh reviewer agent checks each code task (2, 4, 5, 6, 7). It gets the task's diff, this task section and
  the spec, but not the implementer's reasoning. Its findings are fixed before the next task starts.
- At the end, one independent review covers every branch.
- Hardware steps are checked against their measured pass conditions.

**Goal:** A reproducible study workspace on this laptop. It drives the friend's already-calibrated Elbo arms through
`elbo_lerobot`, with all three cameras calibrated (intrinsics, wrist stereo, hand-eye, eye-to-hand) and documented
for replication.

**Architecture:**
- **Repository.** The project repository `SahilRMane/Sensor_Fusion_Project_1` holds two submodules, the forks
  `SahilRMane/elbo` and `SahilRMane/elbo_lerobot`, each on branch `find-and-pour`.
- **Environments.** Each submodule keeps its own pixi environment and tasks: the calibrator and ROS in `elbo`
  on LeRobot 0.6.1; teleop, record and train in `elbo_lerobot` on 0.7.0. The project environment (ROS Jazzy
  plus LeRobot 0.7.0) holds the study's own packages.
- **Week-1 packages:** `fp_cameras` (device config, LeRobot camera strings) and `fp_calibration` (ChArUco,
  intrinsics, FK, hand-eye, stereo, teleop-guided capture).

**Tech Stack:** pixi · ROS 2 Jazzy (robostack) · Python 3.12 · LeRobot 0.7.0 with `lerobot_robot_elbo` · OpenCV ChArUco,
`calibrateCamera`, `stereoCalibrate`, `calibrateHandEye` · pyrealsense2 · MuJoCo (for the FK cross-check) · pytest.

**Spec:** [../specs/2026-12-17-find-and-pour-design.md](../specs/2026-12-17-find-and-pour-design.md)

## Global Constraints

- **No recalibration of the motors.** The arms belong to the friend and are already calibrated. Never run
  `calibrate-follower`, `calibrate-leader`, `align-leader` or `pixi run calibrate`. Never write motor EEPROM.
- Calibration files come from the friend's machine and are never committed:
  - `elbo/config/hardware/elbo.{json,state.yaml,control.yaml,joint_limits.yaml}`
  - `elbo_lerobot/calibration/leader.json` and `elbo_lerobot/calibration/elbo_tool/`
- **One laptop per arm at a time.** ROS and LeRobot never hold the follower's port at the same time.
- LeRobot `==0.7.0` in `elbo_lerobot` and the project. LeRobot `==0.6.1` stays in `elbo`, for the calibrator only.
- **GitHub.**
  - Use local `git`/`gh` as SahilRMane; never the claude.ai GitHub connector.
  - Forks are the `origin` remote, the friend's repositories the `upstream` remote.
  - Study branch name: `find-and-pour`.
  - Opening a pull request to the friend needs the owner's go-ahead.
- Ports and cameras are named only by `/dev/serial/by-id/…`, `/dev/v4l/by-id/…`, `/dev/v4l/by-path/…`, or
  the RealSense serial. Never `/dev/ttyACMn` or `/dev/videoN`.
- **Camera mode** for recording and calibration: every UVC camera at 640×480, 30 fps, MJPG; the D435 at 640×480,
  30 fps. Intrinsics are valid only for the mode they were measured in.
- **Camera names:**
  - `wrist_left`: the existing gripper camera
  - `wrist_right`
  - `scene_d435`: the only scene camera. The scene webcam was dropped on 2026-12-18 (owner's decision
    after the sensor necessity check; see the spec's "Settled after review").
- **Calibration targets:**
  - intrinsics: RMS < 0.5 px;
  - stereo: RMS < 0.5 px, and baseline within 3 mm of a caliper measurement;
  - hand-eye and eye-to-hand: < 5 mm on held-out poses.
- Joint angles for FK come from `lerobot_robot_elbo.twin` (`lerobot_to_ticks` → `ticks_to_radians`), the
  same conversion the friend's twin uses.
- Every commit message ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Hardware tasks update their page in `docs/bringup/`. The plan ends with `docs/learning/week-01.md`.

## Review Focus

1. **The follower jumps when teleop starts.** `elbo_lerobot` moves the follower to the leader's pose at once,
   and nothing in this plan changes that. The capture tool in Task 7 refuses to start unless every joint is
   within 10° (gripper 10%). Pinned in `test_capture_refuses_far_start`.
2. **Leader and follower ports swapped in `local.env`.** Task 3 runs `check-arm` with a hand-move test on each
   arm before anything moves. This step is not automated: it is a checklist step that must be done.
3. **Calibration files that don't match the motors**, for example an older copy from the friend. Task 3's
   read-only twin check must show every joint following. If one disagrees, stop and ask the friend. Never
   recalibrate.
4. **A camera in a different mode or resolution than its calibration.** `fp_cameras` refuses a config whose
   mode differs from the calibration file's `image_width` and `image_height`. Pinned in
   `test_mode_must_match_calibration`.
5. **Weak calibration data.** Blur, few corners, fewer than 10 views or 8 poses, or rotation about one axis
   only must raise, not fit. Pinned in `test_too_few_views_raise`, `test_single_axis_rotation_raises`,
   `test_fewer_than_eight_poses_raise`.

---

## File structure

```text
Sensor_Fusion_Project_1/
├── pixi.toml                 # project env: ROS Jazzy + lerobot 0.7.0 + editable elbo_lerobot/plugin
├── .gitmodules               # elbo, elbo_lerobot (forks, branch find-and-pour)
├── elbo/                     # submodule (calibrator, URDF, ROS; holds follower calibration files)
├── elbo_lerobot/             # submodule (plugin, teleop, record; holds leader calibration files)
├── src/
│   ├── fp_cameras/           # cameras.yaml schema, LeRobot camera string, list tool
│   └── fp_calibration/       # board, intrinsics, kinematics, handeye, stereo, capture
├── tests/test_workspace.py
├── data/calibration/         # <camera>.yaml intrinsics + extrinsics.yaml (committed)
├── hardware/calibration/     # board PNGs, holder STL + source, README
└── docs/
    ├── bringup/              # 01-workspace.md, 02-arms.md, 03-cameras.md, 04-extrinsics.md, README.md
    └── learning/week-01.md   # exists (baseline + first two errors)
```

---

### Task 1: Project repository, submodules and environments

**Files:**
- Create: `pixi.toml`, `.gitignore`, `LICENSE` (Apache-2.0), `README.md`, `tests/test_workspace.py`, `docs/bringup/01-workspace.md`
- Create: `.gitmodules` (through `git submodule add`)
- Move: `docs/` (already written: research, spec, plan, learning) into the new repository root, unchanged

**Interfaces:**
- Produces these project pixi tasks:
  - `test-py`: `pytest tests src -q`
  - `elbo`: `pixi run --manifest-path elbo/pixi.toml`, a pass-through for the elbo env's tasks
  - `lr`: `pixi run --manifest-path elbo_lerobot/pixi.toml`, a pass-through for the elbo_lerobot env's tasks
- Produces the environment variable `ELBO_ROS_WS=$PIXI_PROJECT_ROOT/elbo`. It is set in the project
  `[activation.env]` and in `elbo_lerobot/local.env`, so `elbo_lerobot` finds the submodule instead of `~/Projects/elbo`.
- Project dependencies:
  - the robostack packages in `elbo/pixi.toml`;
  - pypi `lerobot[feetech,intelrealsense]==0.7.0`;
  - `lerobot_robot_elbo = { path = "elbo_lerobot/plugin", editable = true }`;
  - `mujoco`, `scipy`, `pyrealsense2`, `mcap`.
- Activation env sets `CMAKE_GENERATOR = "Ninja"`.

- [ ] **Step 1: Create the study branches on both forks.** Clone each fork into the project, using
  `upstream/main` as the base, then `git switch -c find-and-pour` and `git push -u origin find-and-pour`.
  Then run `git init` in `Sensor_Fusion_Project_1/` and `git submodule add -b find-and-pour <fork url> <name>`
  for both forks. Run `git -C elbo submodule update --init --recursive` to pull in `pick_ik` and the
  feetech driver.
- [ ] **Step 2: Write the failing smoke test** `tests/test_workspace.py`:

```python
def test_lerobot_is_pinned():
    import lerobot; assert lerobot.__version__ == "0.7.0"

def test_elbo_plugin_registers_both_arms():
    from lerobot.robots.config import RobotConfig
    from lerobot.teleoperators.config import TeleoperatorConfig
    import lerobot_robot_elbo  # noqa: F401
    assert "elbo_follower" in RobotConfig.get_known_choices()
    assert "elbo_leader" in TeleoperatorConfig.get_known_choices()

def test_submodules_are_on_the_study_branch():
    for name in ("elbo", "elbo_lerobot"):
        assert git("-C", name, "rev-parse", "--abbrev-ref", "HEAD") == "find-and-pour"

def test_elbo_ros_ws_points_at_the_submodule():
    assert Path(os.environ["ELBO_ROS_WS"]).resolve() == (ROOT / "elbo").resolve()
```

- [ ] **Step 3: Run it and confirm it fails**: `pytest tests -q` outside pixi. Expected: import errors.
- [ ] **Step 4: Write `pixi.toml`, `.gitignore`, `LICENSE` and `README.md`.**
  - `.gitignore`: `.pixi/ build/ install/ log/ data/raw/ data/calib_views/ outputs/ datasets/`.
  - `README.md` outline: Purpose, Hardware, Setup with `git clone --recurse-submodules`, Bring-up, Status, Credits
    (Elbo and elbo_lerobot by AtharvaBhorpe; NormaCore).
- [ ] **Step 5: Install and run all three baselines.**
  - Project: `pixi install && pixi run test-py`. Expected: 4 passed.
  - elbo: `pixi run elbo test`. Expected: 125 tests, 0 failures. Run it with `CMAKE_GENERATOR=Ninja` until Task 2 lands.
  - elbo_lerobot: `pixi run lr test`. Expected: all pass.
- [ ] **Step 6: Record the baselines** (test counts, commit SHAs) in `docs/bringup/01-workspace.md`.
- [ ] **Step 7: Commit and push**: `git add -A && git commit -m "chore: study workspace with elbo and elbo_lerobot submodules"`.
  Then `gh repo create SahilRMane/Sensor_Fusion_Project_1 --public --source . --push`, once the owner confirms the name and visibility.

### Task 2: Ninja build fix in `elbo` (and the upstream pull request)

**Files:**
- Modify: `elbo/pixi.toml` (`[activation.env] CMAKE_GENERATOR = "Ninja"`)
- Modify: `elbo/src/elbo_description/test/test_description.py` (or a new `test_workspace.py` in that package)

**Interfaces:** none. This changes the build only.

- [ ] **Step 1: Write the failing test.** `test_pixi_selects_the_bundled_ninja` parses `elbo/pixi.toml` with
  `tomllib` and asserts `["activation"]["env"]["CMAKE_GENERATOR"] == "Ninja"`.
- [ ] **Step 2: Run it and confirm it fails**: `pixi run elbo test`, with `CMAKE_GENERATOR=Ninja` exported by hand. Expected: 1 failure.
- [ ] **Step 3: Add the activation entry.**
- [ ] **Step 4: Prove it works on a clean build.** Run `unset CMAKE_GENERATOR; rm -rf elbo/build elbo/install elbo/log && pixi run elbo test`.
  Expected: 126 tests, 0 failures, on a machine with no system `make`.
- [ ] **Step 5: Commit on `find-and-pour`** with `git -C elbo commit -m "build: use the environment's Ninja so a clean machine builds"`, then push.
- [ ] **Step 6: Upstream.** Cherry-pick the commit onto a branch `fix/ninja-generator` based on `upstream/main`
  and push it to the fork. **Ask the owner** before running `gh pr create --repo AtharvaBhorpe/elbo`. Write the
  pull request body from the two errors in `docs/learning/week-01.md`.
- [ ] **Step 7: Bump the submodule pointer in the project** and commit with `git commit -m "chore: elbo with Ninja fix"`.

### Task 3: Install the friend's calibration and verify it without writing to the motors (hardware)

Precondition: the owner has the files listed in Global Constraints from the friend. **Blocked until then.**

**Files:**
- Create: `elbo_lerobot/local.env`, untracked (from `local.env.example`)
- Create: `docs/bringup/02-arms.md`

- [ ] **Step 1: Copy the files** into `elbo/config/hardware/` and `elbo_lerobot/calibration/`. Then run
  `git -C elbo status --short config/` and `git -C elbo_lerobot status --short calibration/`. Expected: no
  output, because both folders are ignored.
- [ ] **Step 2: Fill in `local.env`** from `ls /dev/serial/by-id` and `ls /dev/v4l/by-id`. Leave
  `ELBO_CAMERAS` unset for now; Task 4 generates it. Set `ELBO_ROS_WS` to the absolute path of the submodule.
- [ ] **Step 3: Check which port is which** (Review Focus 2): run `pixi run lr check-arm follower`, move only
  the follower's `joint_1` by hand, and run it again. Expected: only the follower's `joint_1` changed. Repeat for
  `leader`. If the arms are swapped, swap the ports in `local.env`.
- [ ] **Step 4: Read-only twin check** (Review Focus 3). Run `pixi run lr ui` and `pixi run lr foxglove`, with
  no stage running.
  - Move each joint of each arm by hand. Expected: its model follows, in the same direction.
  - Put both arms in the same pose. Expected: the solid model and the ghost overlap within about 5° per joint.
  - Record a screenshot and the readings in `02-arms.md`.
- [ ] **Step 5: Elbo's ROS read-only check**: `pixi run elbo real-rviz`, with the port set to the follower's
  by-id path. Expected: in the zero pose every arm joint reads within ±0.05 rad. Record it.
- [ ] **Step 6: Commit** `docs/bringup/02-arms.md`.

### Task 4: Camera configuration (`fp_cameras`)

**Files:**
- Create: `src/fp_cameras/pyproject.toml`, `src/fp_cameras/fp_cameras/{__init__,config,list_cameras}.py`, `config/cameras.yaml`
- Test: `src/fp_cameras/tests/test_config.py`
- Create: `docs/bringup/03-cameras.md`

**Interfaces:**
- Produces:
  - `CameraConfig(name: str, kind: Literal["opencv", "intelrealsense"], device: str | None, serial: str | None,
    width: int, height: int, fps: int, use_depth: bool = False)`
  - `load_camera_config(path: Path) -> dict[str, CameraConfig]`. It validates device paths (by-id or by-path
    only), the three required names, and a serial for the RealSense.
  - `check_against_calibration(cams: dict[str, CameraConfig], calibration_dir: Path) -> None`. It raises if a
    camera's width and height differ from `<calibration_dir>/<name>.yaml`; a missing file is allowed.
  - `to_lerobot_cameras(cams: dict[str, CameraConfig]) -> str`. It returns the value for `ELBO_CAMERAS`.
- Produces the console scripts:
  - `fp-list-cameras`: prints `/dev/v4l/by-id/*-video-index0` and `/dev/v4l/by-path/*-video-index0` with card
    names (`v4l2-ctl --info`), and RealSense serials (`pyrealsense2`);
  - `fp-lerobot-cameras config/cameras.yaml`: prints the `ELBO_CAMERAS` string.

- [ ] **Step 1: Write the failing tests**:

```python
def test_rejects_unstable_device_paths(tmp_path):   # /dev/video2 -> ValueError matching "by-id or by-path"
def test_requires_each_of_the_three_cameras(tmp_path, name):  # each one missing -> ValueError matching its name
def test_realsense_needs_a_serial(tmp_path): ...
def test_mode_must_match_calibration(tmp_path):
    # cameras.yaml wrist_left 640x480, data/calibration/wrist_left.yaml image_width 1280 -> ValueError matching "1280"
def test_lerobot_string_has_the_plugin_fields():
    s = to_lerobot_cameras(CAMS)
    assert "wrist_left: {type: opencv, index_or_path: /dev/v4l/by-id/" in s and "fourcc: MJPG" in s
    assert "scene_d435: {type: intelrealsense, serial_number_or_name: '123456789'" in s and "use_depth: true" in s
```

- [ ] **Step 2: Run the tests and confirm they fail. Step 3: Implement. Step 4: Run the tests and confirm they pass**: `pixi run test-py`.
- [ ] **Step 5: Hardware.**
  - Plug each camera into its final USB port. Put the D435 on USB 3.
  - Fill `config/cameras.yaml` from `fp-list-cameras`. If both U20CAMs report the same by-id name, use their
    by-path entries.
  - Put `ELBO_CAMERAS="$(pixi run fp-lerobot-cameras config/cameras.yaml)"` in `local.env`.
- [ ] **Step 6: All-camera teleop check**: match the arm poses, then run `pixi run lr teleoperate` for 60 s.
  Expected: the loop holds ≥ 29 Hz with the three cameras, read from LeRobot's loop timing log, and the
  terminal shows no camera timeout. Record the rate and any USB errors in `03-cameras.md`.
- [ ] **Step 7: Commit** with `git commit -m "feat(fp_cameras): stable camera config and LeRobot camera string"`.

### Task 5: ChArUco boards and intrinsics (`fp_calibration`, part 1)

**Files:**
- Create: `src/fp_calibration/pyproject.toml`, `fp_calibration/{board,intrinsics,frames}.py`
- Test: `src/fp_calibration/tests/test_board.py`, `test_intrinsics.py`
- Create: `hardware/calibration/{board_large.png,board_small.png,README.md}`
- Output: `data/calibration/{wrist_left,wrist_right,scene_d435}.yaml`

**Interfaces:**
- Produces:
  - `BoardSpec(squares_x, squares_y, square_m, marker_m, dictionary, first_id=0)`
  - `BOARD_LARGE = BoardSpec(7, 5, 0.025, 0.018, "DICT_5X5_100")`
  - `BOARD_SMALL = BoardSpec(5, 4, 0.015, 0.011, "DICT_5X5_100", first_id=50)`
  - `make_board(spec) -> cv2.aruco.CharucoBoard`
  - `render_board_png(spec, path, dpi=300) -> tuple[int, int]`
- Produces:
  - `detect_charuco(gray: np.ndarray, board) -> tuple[np.ndarray, np.ndarray] | None`. Returns None below 6 corners.
  - `is_static(prev_gray, gray, thresh=2.0) -> bool`: mean absolute difference.
  - `calibrate_intrinsics(views, image_size, board) -> IntrinsicResult(K, D, rms, n_views)`. Raises below 10 views.
  - `reprojection_rms(views, K, D, board) -> float`
  - `write_camera_info_yaml(result, camera_name, image_size, path)`. The ROS `camera_info` format, as in `elbo/src/elbo_cameras/config`.
- Produces `fp_calibration.frames.open_camera(cfg: CameraConfig) -> FrameSource` (`.read() -> (stamp_s,
  bgr)`, `.close()`), using `cv2.VideoCapture` with MJPG at the config mode, or `pyrealsense2` for the D435.
- Produces the console script `fp-capture-views --camera NAME --out DIR --n 25`. It saves a view on Space only
  when the board is detected and `is_static` holds.

- [ ] **Step 1: Write the failing tests**:

```python
def test_rendered_board_has_the_printed_size(tmp_path):
    assert render_board_png(BOARD_LARGE, tmp_path / "b.png", dpi=300) == \
        (round(0.175 / 0.0254 * 300), round(0.125 / 0.0254 * 300))
def test_detection_finds_every_inner_corner(tmp_path): ...   # rendered BOARD_LARGE -> 24 ids
def test_small_board_ids_do_not_overlap_the_large_board(): ...
def test_intrinsics_recovered_from_synthetic_views():
    # K_true fx=fy=550, cx=320, cy=240 (640x480), D=0, 20 poses 0.25-0.45 m, 0.2 px noise
    res = calibrate_intrinsics(views, (640, 480), board)
    assert res.K[0, 0] == pytest.approx(550, rel=0.01) and res.rms < 0.5
def test_too_few_views_raise(): ...       # 9 views -> ValueError matching "at least 10 views"
def test_is_static_detects_motion(): ...  # identical -> True; rolled 5 px -> False
```

- [ ] **Step 2: Run the tests and confirm they fail. Step 3: Implement**, using `cv2.aruco.CharucoDetector` and `cv2.calibrateCamera`. **Step 4: Run the tests and confirm they pass.**
- [ ] **Step 5: Print the boards** at 100%. Measure a square with a ruler: expected 25.0 ± 0.2 mm (15.0 mm on
  the small board). If not, write the measured size into the spec constant and `hardware/calibration/README.md`.
  Mount both boards on stiff card or acrylic.
- [ ] **Step 6: Calibrate the three cameras.**
  - Capture 25 views per camera at 640×480 and solve.
  - Check the existing `elbo_cameras` calibration of `wrist_left`, which was made at 1280×720, against the new
    one. It does not apply at 640×480, so expect to replace it.
  - For `scene_d435`, compare the ChArUco K with the factory intrinsics from `pyrealsense2`. Expected: within 1%.
  - Write the three yaml files and record each RMS in `03-cameras.md`. Expected: < 0.5 px.
- [ ] **Step 7: Commit** with `git commit -m "feat(fp_calibration): ChArUco boards and intrinsics"`.

### Task 6: Forward kinematics and hand-eye solvers (`fp_calibration`, part 2; no hardware)

**Files:**
- Create: `fp_calibration/kinematics.py`, `fp_calibration/handeye.py`
- Test: `tests/test_kinematics.py`, `tests/test_handeye.py`

**Interfaces:**
- Produces:
  - `load_chain(urdf: Path, tip: str = "tool0") -> Chain`: the serial joint chain from `base_link` to `tip`.
  - `fk(chain: Chain, radians: Mapping[str, float]) -> np.ndarray`: 4×4 `T_base_tip`.
  - `follower_radians(observation: Mapping[str, float], lerobot_calibration: dict, record: dict) -> dict[str, float]`.
    Converts LeRobot `<joint>.pos` values with `lerobot_robot_elbo.twin.lerobot_to_ticks` and `ticks_to_radians`.
- Produces:
  - `board_pose(corners, ids, board, K, D) -> np.ndarray` (4×4 `T_cam_board`)
  - `solve_eye_in_hand(T_base_tool: list[np.ndarray], T_cam_board: list[np.ndarray]) -> np.ndarray` (`T_tool_cam`)
  - `solve_eye_to_hand(T_base_tool, T_cam_board) -> np.ndarray` (`T_base_cam`)
  - `pose_error(T_a, T_b) -> tuple[float, float]` (metres, radians)
  - `check_pose_diversity(T_base_tool) -> None`

- [ ] **Step 1: Write the failing tests**:

```python
def test_fk_matches_mujoco():
    # elbo/src/elbo_description/urdf/elbo.sim.urdf; 20 random joint vectors inside the URDF limits;
    # compare fk(load_chain(urdf, "wrist"), q) with MuJoCo's xpos/xmat for body "wrist"
    assert max_pos_err < 1e-6 and max_rot_err < 1e-6
def test_fk_zero_pose_points_the_tool_forward():
    T = fk(load_chain(URDF), dict.fromkeys(JOINTS, 0.0))
    # L-shaped zero pose: upper arm vertical, forearm and tool horizontal on +X
    assert 0.2 < T[0, 3] < 0.45 and abs(T[1, 3]) < 0.03 and T[2, 3] > 0.15
    assert T[:3, 2] @ [1, 0, 0] > 0.99                     # tool approach axis (+Z) points forward
def test_follower_radians_matches_the_twin(): ...           # same numbers as twin.ticks_to_radians(lerobot_to_ticks(...))
def test_eye_to_hand_recovers_the_camera_pose():
    # X_true = T_base_cam; 15 tool poses rotating about all axes; T_tool_board fixed;
    # T_cam_board = inv(X_true) @ T_base_tool @ T_tool_board with 0.5 mm / 0.1 deg noise
    err_m, err_rad = pose_error(solve_eye_to_hand(Tbt, Tcb), X_true)
    assert err_m < 0.002 and err_rad < math.radians(0.3)
def test_eye_in_hand_recovers_the_camera_pose(): ...        # same tolerances for T_tool_cam
def test_single_axis_rotation_raises(): ...                  # ValueError matching "two axes"
def test_fewer_than_eight_poses_raise(): ...                 # ValueError matching "at least 8 poses"
```

- [ ] **Step 2: Run the tests and confirm they fail. Step 3: Implement.**
  - **FK:** a product of each joint's origin transform (xyz, rpy) with the rotation about its axis.
  - **Hand-eye:** `cv2.calibrateHandEye` with `CALIB_HAND_EYE_PARK`. Eye-to-hand passes the inverted
    base→tool transforms, following the OpenCV convention.
  - **Diversity check:** the second singular value of the stacked relative-rotation axes must be ≥ 0.2.
- [ ] **Step 4: Run the tests and confirm they pass**: `pixi run test-py`.
- [ ] **Step 5: Commit** with `git commit -m "feat(fp_calibration): URDF forward kinematics and hand-eye solvers"`.

### Task 7: Teleop-guided capture and scene-camera extrinsics (hardware)

**Files:**
- Create: `fp_calibration/capture_poses.py` (console script `fp-capture-poses`)
- Create: `hardware/calibration/board_holder.stl` + source: a plate the jaws clamp, with `BOARD_SMALL` glued on
- Test: `tests/test_capture_poses.py`
- Output: `data/calibration/extrinsics.yaml`. Create: `docs/bringup/04-extrinsics.md`

**Interfaces:**
- Consumes `ElboFollower` and `ElboLeader` from `lerobot_robot_elbo`, `open_camera` (Task 5), `follower_radians`,
  `fk`, `board_pose` and the solvers (Task 6).
- Produces:
  - `start_allowed(leader: Mapping[str, float], follower: Mapping[str, float], max_deg: float = 10.0, max_gripper: float = 10.0) -> tuple[bool, list[str]]`
  - `is_still(history: Sequence[Mapping[str, float]], max_deg: float = 0.2) -> bool`: the joint spread over the last 15 samples, which is 0.5 s at 30 Hz.
  - `fp-capture-poses --camera NAME --out DIR --n 15`. It runs the teleop loop at 30 Hz. On Enter, it waits until
    `is_still`, then saves the follower observation and the camera frame to `DIR/pose_XX.npz`.
- Produces the `extrinsics.yaml` schema: a list of `{parent, child, xyz: [x, y, z], quat_xyzw: [...], rms_m, n_poses, date}`.

- [ ] **Step 1: Write the failing tests**:

```python
def test_capture_refuses_far_start():
    ok, far = start_allowed(pose(joint_3=25.0), pose())
    assert not ok and far == ["joint_3"]
def test_is_still_needs_half_a_second_of_calm(): ...   # 14 calm samples -> False; 15 within 0.2 deg -> True
```

- [ ] **Step 2: Run the tests and confirm they fail. Step 3: Implement.** If `start_allowed` fails, the CLI prints
  the far joints and exits without connecting the follower's torque. **Step 4: Run the tests and confirm they pass.**
- [ ] **Step 5: Print and clamp the board holder.** Collect 15 poses for `scene_d435`, with
  the tool within 25 cm of the base and the wrist rotated about all three axes. Solve with `solve_eye_to_hand`.
- [ ] **Step 6: Verify on 5 held-out poses.** Compare the board origin seen by the camera, transformed into
  `base_link`, with `fk × T_tool_board`. Expected: < 5 mm each. Write `extrinsics.yaml` and record the results
  in `04-extrinsics.md`.
- [ ] **Step 7: Commit** with `git commit -m "feat(fp_calibration): teleop-guided capture and scene extrinsics"`.

### Task 8: Wrist stereo and eye-in-hand (hardware)

Precondition: `wrist_right` is mounted rigidly next to `wrist_left`. A temporary mount is fine. Plan 2's final
mount repeats Steps 5–6.

**Files:**
- Create: `fp_calibration/stereo.py`
- Test: `tests/test_stereo.py`
- Modify: `data/calibration/extrinsics.yaml`, `docs/bringup/04-extrinsics.md`

**Interfaces:**
- Produces:
  - `pair_frames(stamps_left, stamps_right, max_dt=0.005) -> list[tuple[int, int]]`
  - `calibrate_stereo(views_left, views_right, K1, D1, K2, D2, image_size, board) -> StereoResult(R, T, rms, n_pairs)`.
    Uses only the IDs seen in both views of a pair, with the intrinsics fixed.
- Produces the `fp-capture-views --stereo LEFT RIGHT` mode. It saves a pair only when `pair_frames` matches the
  two frames, both are static, and both detect the board.

- [ ] **Step 1: Write the failing tests**:

```python
def test_pair_frames_respects_max_dt():
    assert pair_frames([0.000, 0.033, 0.066], [0.002, 0.045, 0.067]) == [(0, 0), (2, 2)]
def test_stereo_recovers_the_baseline():
    # synthetic pair, T_true = (0.060, 0, 0), R = I, 15 board poses, 0.2 px noise
    assert np.linalg.norm(res.T.ravel() - [0.060, 0, 0]) < 0.001 and res.rms < 0.5
```

- [ ] **Step 2: Run the tests and confirm they fail. Step 3: Implement**, using `cv2.stereoCalibrate` with `CALIB_FIX_INTRINSIC`. **Step 4: Run the tests and confirm they pass.**
- [ ] **Step 5: Calibrate on hardware.**
  - Capture 25 stereo pairs with the wrist still, holding the board still at each pose. Expected: RMS < 0.5 px,
    and |T| within 3 mm of the caliper baseline.
  - Run `fp-capture-poses --camera wrist_left`, with the large board fixed on the table, and solve `T_tool_wrist_left`.
- [ ] **Step 6: Verify.**
  - The chained `T_tool_wrist_left · T_left_right` against a direct solve for `wrist_right`. Expected: < 3 mm.
  - Five board corners measured through `wrist_left`, then touched with the jaw tips under teleop. Expected: < 5 mm.
  - Append both frames to `extrinsics.yaml`.
- [ ] **Step 7: Commit** with `git commit -m "feat(fp_calibration): wrist stereo and eye-in-hand"`.

### Task 9: Replication guide and week-1 learning note

**Files:**
- Create: `docs/bringup/README.md`: steps 01→04, time per step, known pitfalls
- Create: `hardware/README.md`: parts so far, USB port map, photos
- Modify: `README.md`, `docs/learning/week-01.md`

- [ ] **Step 1: Write the replication guide** from pages 01–04, as numbered steps with exact commands. It
  includes how to get calibration files for arms someone else calibrated.
- [ ] **Step 2: Finish the learning note.** It has 5 sections:
  1. What we built.
  2. Why: shared arms, fork and submodule flow, calibration targets.
  3. Every error, how it was found, and the fix. The first two are already written.
  4. The concepts used: AX = XB hand-eye, reprojection error, intrinsics depend on the camera mode, rolling shutter.
  5. Open questions for Plan 2.
- [ ] **Step 3: Full check**: `pixi run test-py && pixi run elbo test && pixi run lr test`. Expected: 0 failures.
- [ ] **Step 4: Commit and push** the project and both forks' `find-and-pour` branches.

---

## Roadmap of later plans

| Plan | Week | Scope |
|---|---|---|
| 2 | 2 | Firmware (ESP32-S3 wrist, UNO R4 scale); `fp_sensors` bridges with clock offset; tap-test sync; final wrist mount (repeat Task 8 Steps 5–6); `elbo_follower` plugin gains the sensor features; MCAP side channel; `fp_record`; Foxglove panels |
| 3 | 3 | Task rig, score sheet, seed list, 120 demos; `fp_sim` MuJoCo scene with particle rice; sysid |
| 4 | 4 | ACT, Multitask DiT, SmolVLA; π0.5 on Brev; PPO, FastTD3, TRPO in simulation; `Policy` interface; roster review |
| 5 | 5 | ROS side: D435 planning scene, classical state machine with PI/LQR pour, MPPI; `fp_detector`, `fp_supervisor`; sim-to-real RL; real-arm RL |
| 6 | 6 | Claude agent over MCP (`claude -p`), world-model method, ablations |
| 7 | 7 | `fp_eval` runner, injected failures, evaluation runs |
| 8 | 8 | Analysis metrics and statistics, dataset release (Sah1lMane, CC-BY-4.0), write-up, stretch goals |
