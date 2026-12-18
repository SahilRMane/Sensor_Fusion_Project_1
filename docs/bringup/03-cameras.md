# 03 · Cameras

The three study cameras are named in `config/cameras.yaml`, and the `fp_cameras` package turns that file into
LeRobot's camera string.

| Name | Camera | Mode |
|---|---|---|
| `wrist_left`, `wrist_right` | Innomaker U20CAM-720P pair on the wrist | 640×480 at 30 fps, MJPG |
| `scene_d435` | Intel RealSense D435, on USB 3. The only scene camera | 640×480 at 30 fps, color + depth |

The scene webcam was dropped on 2026-12-18: the D435 already gives the scene view and depth. The loader
still accepts extra cameras in the file, so one can be added back for a later project.

## Rules the loader enforces

- **Device paths:** UVC cameras use `/dev/v4l/by-id/…` or `/dev/v4l/by-path/…` only. `/dev/videoN` numbers
  change when a camera is replugged.
  - If only one U20CAM appears under by-id while both are plugged in, they share a serial and udev made one
    name for both: use by-path. By-path names the USB port, so each camera has to stay in its port.
- **Devices:** two cameras on the same device path are refused.
- **Fields:** each kind has a fixed set of fields. Unknown or misspelt fields (`usedepth`) and wrong types
  (`use_depth: "false"`) are refused.
  - Quote the RealSense serial. YAML reads an unquoted `036522072133` as an octal number, which changes the
    value.
- **Placeholders:** the committed template's `SET_ME` entries are refused until they're filled in.
- **Required cameras:** all three names must be present.
- **RealSense:** the D435 needs its serial number.
- **Mode:** `fp-lerobot-cameras` refuses a mode that differs from the one the camera's intrinsics in
  `data/calibration/<name>.yaml` were calibrated at (`check_against_calibration`).

## Set up

```bash
pixi run fp-list-cameras                                   # stable paths, card names, RealSense serials
$EDITOR config/cameras.yaml                                # replace the SET_ME entries
s=$(pixi run -q fp-lerobot-cameras config/cameras.yaml) && echo "ELBO_CAMERAS=\"$s\"" >> elbo_lerobot/local.env
```

The `&&` matters. If the command fails, an empty `ELBO_CAMERAS` would quietly fall back to the wrist camera
alone.

- **Keep `ELBO_WRIST_CAM` set** in `local.env`. elbo_lerobot's `_camera-setup` step, which runs before every
  camera task, turns off dynamic frame rate on that one device. A missing value makes every camera task fail.
- The other UVC cameras keep dynamic frame rate. If the loop rate drops in dim light, check that control
  first: `v4l2-ctl -d <device> --list-ctrls`.

`ELBO_CAMERAS` replaces the default, which is the wrist camera alone. Two tests guard it:
- `test_lerobot_cli_accepts_the_string` parses the string the same way `lerobot-teleoperate` does;
- `test_elbo_lerobot_env_can_open_every_camera_kind` checks that the environment teleop runs in (elbo_lerobot)
  has the RealSense driver.

## All-camera teleop check

Waiting for the hardware: Plan 1 Task 4, Steps 5–6. Match the two arms' poses, then run
`pixi run lr teleoperate` for 60 s.

| Check | Expected | Measured |
|---|---|---|
| Loop rate with three cameras (LeRobot loop timing log) | ≥ 29 Hz | — |
| Camera timeouts / USB errors | none | — |

## Open question

The spec and the hardware disagree here. The spec says one of the two U20CAMs is the gripper camera already
on the follower, and the plan calls it `wrist_left`. The friend's `local.env` names that camera
`FHD_C3_Camera`.
- If that is a U20CAM's USB name, its unique by-id path goes into `wrist_left`.
- If not, the follower has a third wrist camera, and the spec needs a decision.
