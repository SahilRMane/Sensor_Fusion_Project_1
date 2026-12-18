"""Wrist sensor mount for the Elbo / ElRobot gripper: two Innomaker U20CAM-720P (stereo) and the IMU.

Concept v0. One rigid tilted plate carries both camera boards and, below them, a "chin" for the IMU (and
optionally the ESP32-S3 Zero). Everything sensing sits in one plane, so the IMU axes are aligned with the
cameras and the stereo baseline cannot flex. The foot copies ElRobot's gripper camera mount
(norma-core/hardware/elrobot, MIT), so it fits the same pad on the gripper.

Frame (mm): origin at the foot's underside, which sits on the gripper's camera pad. +x points toward the
jaws, +z up away from the gripper, +y to the side. In the ElRobot Gripper_Base.stl frame the mount sits at
translate(-12.1, 0, 50.5).

Run: pixi run -e cad python hardware/wrist_mount/wrist_mount.py   (writes build/ next to this file)
"""

from math import cos, radians, sin
from pathlib import Path

import cadquery as cq

# ---- parameters (verify the starred ones against the parts in hand) -------------------------------------
TILT_DEG = 25.0  # cameras look 25 deg below horizontal, like ElRobot's mount and Elbo's URDF camera_link
BASELINE = 40.0  # stereo baseline, lens centre to lens centre
BOARD = 32.0  # * U20CAM-720P board is 32 x 32 (manual); confirm with calipers
HOLE_PITCH = 27.0  # * mounting-hole square; ElRobot's U20CAM-1080P mount uses 27 mm
HOLE_D = 2.0  # M2 self-tapping into PLA, as ElRobot
WINDOW = (17.0, 26.0)  # lens-holder window (along the plate's up axis, along y), from ElRobot's mount
PLATE_T = 4.0
CAM_ZONE = 35.0  # plate height around each camera
CHIN = 24.0  # plate below the cameras, for the IMU / ESP32
MARGIN = 2.5  # plate edge beyond the outer mounting holes
CAM_CENTRE = (2.3, 0.0, 60.9)  # mid-plate centre of the camera zone (ElRobot mount, measured)
IMU = (25.4, 17.8, 20.32)  # * Adafruit LSM6DSOX 4438: board w, h, hole spacing (M2.5)
ESP32 = (18.0, 23.5)  # * Waveshare ESP32-S3-Zero
WITH_ESP32_BAY = True

# ElRobot foot (measured from CameraMount_square_27mm.stl). The flange is a tapered key that slides into the
# gripper's slot (narrow end first) and is locked by two M3 screws; the stalk root is an arrow that leaves
# both screw holes open from above.
FLANGE_OUTLINE = [(-0.41, -7.29), (0.08, -7.89), (10.05, -9.82), (12.01, -8.2), (12.01, 8.2), (10.05, 9.82), (0.08, 7.89), (-0.41, 7.29)]
FLANGE_T = 2.5
FOOT_HOLES = [(9.3, 7.0), (9.3, -7.0)]
FOOT_HOLE_D = 3.48
STALK_ROOT = [(-0.41, -7.9), (2.3, -7.9), (9.9, 0.0), (2.3, 7.9), (-0.41, 7.9)]  # back-left, front, back-right

t = radians(TILT_DEG)
UP = cq.Vector(sin(t), 0, cos(t))  # along the plate, upward
LOOK = cq.Vector(cos(t), 0, -sin(t))  # lens direction (plate normal, front side)
SIDE = cq.Vector(0, 1, 0)
C = cq.Vector(*CAM_CENTRE)
WIDTH = BASELINE + HOLE_PITCH + 2 * (MARGIN + HOLE_D / 2 + 1.0)
S_TOP, S_BOT = CAM_ZONE / 2, -(CAM_ZONE / 2 + CHIN)  # plate extent along UP, from C


def at(s: float, y: float, n: float = 0.0) -> cq.Vector:
    """Point on the plate: s along UP, y along SIDE, n along LOOK (0 = mid-plate)."""
    return C + UP * s + SIDE * y + LOOK * n


def plate_plane(s: float = 0.0, n: float = 0.0) -> cq.Plane:
    return cq.Plane(origin=at(s, 0, n), xDir=SIDE, normal=LOOK)


def plate() -> cq.Workplane:
    h = S_TOP - S_BOT
    body = (
        cq.Workplane(plate_plane((S_TOP + S_BOT) / 2, -PLATE_T / 2))
        .rect(WIDTH, h)
        .extrude(PLATE_T)
        .edges(cq.selectors.ParallelDirSelector(LOOK)).fillet(3.0)
    )
    for y in (-BASELINE / 2, BASELINE / 2):
        cam = cq.Workplane(plate_plane(0, -PLATE_T / 2)).center(y, 0)
        window = cam.rect(WINDOW[1], WINDOW[0]).extrude(PLATE_T).edges(cq.selectors.ParallelDirSelector(LOOK)).chamfer(4.0)
        holes = cam.rect(HOLE_PITCH, HOLE_PITCH, forConstruction=True).vertices().circle(HOLE_D / 2).extrude(PLATE_T)
        body = body.cut(window).cut(holes)
    # IMU on the back of the chin, centred; ESP32 bay beside it.
    chin_mid = S_BOT + CHIN / 2 - 1.0
    imu = cq.Workplane(plate_plane(chin_mid, -PLATE_T / 2)).rect(IMU[2], 0, forConstruction=True).vertices()
    body = body.cut(imu.circle(2.5 / 2 - 0.15).extrude(PLATE_T))  # M2.5 self-tapping
    if WITH_ESP32_BAY:
        # Two zip-tie slots that strap the ESP32-S3-Zero to the back of the chin.
        for y in (WIDTH / 2 - 4.5 - ESP32[0] - 1.5, WIDTH / 2 - 4.5 + 1.5):
            slot = cq.Workplane(plate_plane(chin_mid, -PLATE_T / 2)).center(y - 0.75, 0).rect(1.5, 5.0)
            body = body.cut(slot.extrude(PLATE_T))
    return body


def stalk() -> cq.Workplane:
    """Loft from ElRobot's stalk root to the plate's bottom edge."""
    z0 = FLANGE_T
    root = cq.Wire.makePolygon([cq.Vector(x, y, z0) for x, y in STALK_ROOT], close=True)
    w = WIDTH / 2 - 6.0
    s, front, back = S_BOT + 0.5, PLATE_T / 2, -PLATE_T / 2 - 6.0  # a 6 mm lip behind the plate
    top = cq.Wire.makePolygon(
        [at(s, -w, back), at(s, -w, front), at(s, 0, front), at(s, w, front), at(s, w, back)], close=True
    )
    return cq.Workplane().add(cq.Solid.makeLoft([root, top], True))


def foot() -> cq.Workplane:
    f = cq.Workplane("XY").polyline(FLANGE_OUTLINE).close().extrude(FLANGE_T)
    return f.cut(cq.Workplane("XY").pushPoints(FOOT_HOLES).circle(FOOT_HOLE_D / 2).extrude(FLANGE_T))


def mount() -> cq.Workplane:
    return foot().union(stalk()).union(plate())


def placeholders() -> dict[str, cq.Workplane]:
    """Bought parts, for renders and clearance checks only (not printed)."""
    parts = {}
    boards = None
    lenses = None
    for y in (-BASELINE / 2, BASELINE / 2):
        b = cq.Workplane(plate_plane(0, -PLATE_T / 2 - 1.6)).center(y, 0).rect(BOARD, BOARD).extrude(1.6)
        holder = cq.Workplane(plate_plane(0, -PLATE_T / 2)).center(y, 0).rect(14, 14).extrude(PLATE_T + 2.0)
        lens = cq.Workplane(plate_plane(0, PLATE_T / 2 + 2.0)).center(y, 0).circle(7.0).extrude(9.0)
        usb = cq.Workplane(plate_plane(-BOARD / 2 + 4, -PLATE_T / 2 - 1.6 - 4.0)).center(y, 0).rect(9, 8).extrude(4.0)
        boards = b.union(usb) if boards is None else boards.union(b).union(usb)
        lenses = holder.union(lens) if lenses is None else lenses.union(holder).union(lens)
    parts["camera_boards"] = boards
    parts["lenses"] = lenses
    chin_mid = S_BOT + CHIN / 2 - 1.0
    parts["imu"] = cq.Workplane(plate_plane(chin_mid, -PLATE_T / 2 - 2.6)).rect(IMU[0], IMU[1]).extrude(1.6)
    if WITH_ESP32_BAY:
        parts["esp32"] = (
            cq.Workplane(plate_plane(chin_mid, -PLATE_T / 2 - 5.0)).center(WIDTH / 2 - 4.5 - ESP32[0] / 2, 0)
            .rect(ESP32[0], ESP32[1]).extrude(5.0)
        )
    return parts


if __name__ == "__main__":
    out = Path(__file__).parent / "build"
    out.mkdir(exist_ok=True)
    m = mount()
    cq.exporters.export(m, str(out / "wrist_mount.step"))
    cq.exporters.export(m, str(out / "wrist_mount.stl"), tolerance=0.05, angularTolerance=0.1)
    for name, part in placeholders().items():
        cq.exporters.export(part, str(out / f"preview_{name}.stl"), tolerance=0.1)
    bb = m.val().BoundingBox()
    print(f"mount: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, volume {m.val().Volume() / 1000:.1f} cm3, "
          f"width {WIDTH:.1f} mm, baseline {BASELINE} mm, lens centre height {at(0, 0).z:.1f} mm above the pad")
