# Wrist sensor mount

Holds the two Innomaker U20CAM-720P boards (stereo pair) and the IMU on the Elbo gripper. It uses
the same slide-in foot and M3 screws as ElRobot's own camera mount. The ESP32-S3-Zero that reads the
IMU goes in one of two places:

| | A: on the mount | B: on the forearm (recommended) |
|---|---|---|
| Printed parts | `wrist_mount_A_esp_on_mount` | `wrist_mount_B_esp_on_forearm` + `forearm_esp_cradle` |
| Across the wrist joints | 3 USB cables | 2 USB cables + a 4-wire I²C cable (~40 cm) |

Concept only: measure the camera board (32 mm square, holes on a 27 mm square assumed) before printing.

## How each board is held (no glue)

- **Camera boards:** M2×6 self-tapping screws, 4 per board, as on ElRobot's mount.
- **IMU (Adafruit LSM6DSOX):** M2.5×6 screws into M2.5 brass heat-set inserts in two bosses, plus a rail
  under the lower edge so the board can't rock. Connect it with the STEMMA QT plug; don't solder headers.
- **ESP32-S3-Zero:** it has no mounting holes. Four corner tabs locate it, and removable double-sided
  foam tape holds it.
- **Forearm cradle (B):** one 12 mm × 200 mm hook-and-loop strap goes through the groove underneath and
  around the forearm. No holes in the arm. A small zip tie through the lip relieves strain on the IMU cable.

## Build and check

```bash
pixi run -e cad python hardware/wrist_mount/wrist_mount.py        # mounts A and B: STEP, STL, part previews
pixi run -e cad python hardware/wrist_mount/forearm_cradle.py     # forearm cradle
pixi run -e cad python hardware/wrist_mount/tools/check_motion.py # joint sweeps: clearance to the arm
pixi run -e cad python hardware/wrist_mount/tools/export_web.py   # build/web/models.json for the 3D page
```

`tools/check_motion.py` sweeps every joint through its URDF limits and flags any pose where a new part
comes within 2 mm of the arm. Results for v1: no contact anywhere. The mount comes closest to the wrist
link, 10.7 mm (ElRobot's stock mount: 9.0 mm). The cradle keeps 0.7 mm from the upper arm at the
elbow's −100° end stop, where the bare forearm itself is 2.1 mm away.

The check changed the design. In v0 the IMU sat below the cameras. The plate leans back 25°, so that
band moved the plate's lower edge toward the wrist link and touched it during gripper roll. In v1 the
band is above the cameras. Set `BAND_AT = "below"` in `wrist_mount.py` to reproduce the contact.

## Frames and sources

- `tools/arm.py` poses Elbo's URDF meshes. It places the mount on the gripper with an axis-aligned fit
  of ElRobot's `Gripper_Base.stl` to the URDF gripper mesh (median gap 1.1 mm; the URDF mesh is a
  slightly different revision). It places the cradle on the forearm's flat top face, between the elbow
  and the roll-servo housing.
- The foot geometry, `Gripper_Base.stl` and `CameraMount_square_27mm.stl` come from NormaCore ElRobot
  (`norma-core/hardware/elrobot`, MIT). The overlap check expects the two STLs in `build/ref/`.
- `build/` is not tracked; regenerate it with the commands above.
