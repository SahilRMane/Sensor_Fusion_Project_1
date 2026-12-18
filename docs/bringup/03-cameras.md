# 03 · Cameras

The four study cameras are named in `config/cameras.yaml`, and the `fp_cameras` package turns that file into
LeRobot's camera string.

| Name | Camera | Mode |
|---|---|---|
| `wrist_left`, `wrist_right` | Innomaker U20CAM-720P pair on the wrist | 640×480 at 30 fps, MJPG |
| `scene_webcam` | scene webcam | 640×480 at 30 fps, MJPG |
| `scene_d435` | Intel RealSense D435, on USB 3 | 640×480 at 30 fps, color + depth |

## Rules the loader enforces

- **Device paths:** UVC cameras use `/dev/v4l/by-id/…` or `/dev/v4l/by-path/…` only. `/dev/videoN` numbers
  change when a camera is replugged.
  - If the two U20CAMs report the same by-id name (no serial in their firmware), use by-path. By-path names
    the USB port, so each camera has to stay in its port.
- **Required cameras:** all four names must be present.
- **RealSense:** the D435 needs its serial number.
- **Mode:** `check_against_calibration` refuses a mode that differs from the one the camera's intrinsics in
  `data/calibration/<name>.yaml` were calibrated at.

## Set up

```bash
pixi run fp-list-cameras                                   # stable paths, card names, RealSense serials
$EDITOR config/cameras.yaml                                # replace the SET_ME entries
echo "ELBO_CAMERAS=\"$(pixi run -q fp-lerobot-cameras config/cameras.yaml)\"" >> elbo_lerobot/local.env
```

`ELBO_CAMERAS` replaces the default, which is the wrist camera alone. The test
`test_lerobot_cli_accepts_the_string` parses the string the same way `lerobot-teleoperate` does.

## All-camera teleop check

Waiting for the hardware: Plan 1 Task 4, Steps 5–6. Match the two arms' poses, then run
`pixi run lr teleoperate` for 60 s.

| Check | Expected | Measured |
|---|---|---|
| Loop rate with four cameras (LeRobot loop timing log) | ≥ 29 Hz | — |
| Camera timeouts / USB errors | none | — |

## Open question

The friend's `local.env` lists a wrist camera, `FHD_C3_Camera`, which is already on the follower. Keep it as a
fifth camera, or replace it with the U20CAM pair? This decides whether `cameras.yaml` gets a `wrist`
entry.
