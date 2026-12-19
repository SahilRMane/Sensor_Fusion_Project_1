# Wrist sensor mount

Holds the two Innomaker U20CAM-720P boards (stereo pair) and the INMP441 microphone on the Elbo gripper.
It uses the same slide-in foot and M3 screws as ElRobot's own camera mount. The piezo disc sits on a jaw,
not on the mount. The ESP32-S3-Zero that reads the microphone and the piezo goes in one of two places:

| | A: on the mount (chosen 2026-12-19) | B: on the forearm |
|---|---|---|
| Printed parts | `wrist_mount_A_esp_on_mount` | `wrist_mount_B_esp_on_forearm` + `forearm_esp_cradle` |
| Across the wrist joints | 3 USB cables | 2 USB cables + 7 thin wires (5 microphone, 2 piezo), ~40–50 cm |
| Piezo wire (weak analog signal) | ~15 cm | ~50 cm, past the servos |
| Extra mass on the gripper (estimate, not weighed) | ~10 g: ESP32, its tabs, USB plug | none; ~10 g on the forearm instead |

A is chosen because the piezo is the study's main cue for finding the rice cup, and a long
high-impedance wire past the servo motors picks up noise. B is the fallback if the third USB cable
hinders the wrist.

Weight: B is lighter on the wrist, but only by about 10 g. With the arm stretched out, A adds about
0.035 N·m at the shoulder and B about 0.017 N·m. The difference is under 1% of the servo's 2.94 N·m
stall torque; a loaded 150 g cup adds about 0.6 N·m. Tie the ESP32's USB cable to the forearm so the
cable's weight does not hang on the wrist.

v2 (2026-12-18) removes the IMU, which was dropped from the study, with its bosses, inserts and rail.

Concept only: measure the camera board (32 mm square, holes on a 27 mm square assumed; the vendor's
drawing suggests about 28 mm) before printing.

## How each board is held (no glue)

- **Camera boards:** M2×6 self-tapping screws, 4 per board, as on ElRobot's mount.
- **Microphone (INMP441 breakout, round 14 mm assumed):** removable double-sided foam tape on the back
  of the plate. The sound port, on the flat side of the board, sits over a 3 mm hole through the plate,
  so the microphone listens forward, toward the jaws. Punch a hole in the tape so it does not cover the port.
- **ESP32-S3-Zero:** it has no mounting holes. Four corner tabs locate it, and removable double-sided
  foam tape holds it.
- **Piezo disc (27 mm):** thin plain double-sided tape, brass side on a flat part of a jaw's outer face.
  No foam: the disc senses vibration through the jaw. Leave a slack loop in its wire, because the jaw slides.
- **Forearm cradle (B):** one 12 mm × 200 mm hook-and-loop strap goes through the groove underneath and
  around the forearm. No holes in the arm. A small zip tie through the lip relieves strain on the sensor cable.

## Build and check

```bash
pixi run -e cad python hardware/wrist_mount/wrist_mount.py        # mounts A and B: STEP, STL, part previews
pixi run -e cad python hardware/wrist_mount/forearm_cradle.py     # forearm cradle
pixi run -e cad python hardware/wrist_mount/tools/check_motion.py # joint sweeps: clearance to the arm
pixi run -e cad python hardware/wrist_mount/tools/export_web.py   # build/web/models.json for the 3D page
```

`tools/check_motion.py` sweeps every joint through its URDF limits and flags any pose where a new part
comes within 2 mm of the arm. Results for v2: no contact anywhere. The mount comes closest to the wrist
link, 10.8 mm (ElRobot's stock mount: 9.0 mm), and to the forearm, 11.5 mm. The cradle keeps 0.7 mm
from the upper arm at the elbow's −100° end stop, where the bare forearm itself is 2.1 mm away.

The check changed the design. In v0 the band for the small boards sat below the cameras. The plate leans
back 25°, so that band moved the plate's lower edge toward the wrist link and touched it during gripper
roll. Since v1 the band is above the cameras. Set `BAND_AT = "below"` in `wrist_mount.py` to reproduce the contact.

## Frames and sources

- `tools/arm.py` poses Elbo's URDF meshes. It places the mount on the gripper with an axis-aligned fit
  of ElRobot's `Gripper_Base.stl` to the URDF gripper mesh (median gap 1.1 mm; the URDF mesh is a
  slightly different revision). It places the cradle on the forearm's flat top face, between the elbow
  and the roll-servo housing.
- The foot geometry, `Gripper_Base.stl` and `CameraMount_square_27mm.stl` come from NormaCore ElRobot
  (`norma-core/hardware/elrobot`, MIT). The overlap check expects the two STLs in `build/ref/`.
- `build/` is not tracked; regenerate it with the commands above.
