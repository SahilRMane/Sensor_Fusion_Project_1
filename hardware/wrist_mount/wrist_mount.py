"""Wrist sensor mount for the Elbo / ElRobot gripper: two Innomaker U20CAM-720P (stereo) and the microphone.

Concept v2. One rigid tilted plate carries both camera boards, so the stereo baseline cannot flex. A band
above the cameras carries the INMP441 microphone and, in arrangement A, the ESP32-S3-Zero.
v2 removes the IMU (dropped from the study on 2026-12-18): its bosses, inserts and rail are gone.
The band is above the cameras, not below: the plate leans back 25 deg, so a band below ("chin", concept v0)
moved the plate's lower edge back toward the wrist link and touched it as the gripper rolled (0.2 mm,
tools/check_motion.py). Above, it leans forward, away from the wrist, and stays behind the lenses.
The foot copies ElRobot's gripper camera mount (norma-core/hardware/elrobot, MIT), so it fits the same pad.

Two arrangements:
  A  ESP32-S3-Zero on the mount, in a tray beside the microphone (short piezo and microphone wires).
  B  ESP32-S3-Zero on the forearm (forearm_cradle.py); the mount carries only the cameras and the microphone.

Nothing is glued. Camera boards: M2 self-tapping screws, as ElRobot. Microphone and ESP32 (no mounting holes):
removable double-sided foam tape. The microphone's sound port (on the flat side of its board) sits over a hole
through the plate, so it listens forward, toward the jaws; the tape needs a hole over the port. Four corner
tabs locate the ESP32.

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
BAND = {"A": 27.0, "B": 17.0}  # extra plate for the microphone (B), or the microphone and the ESP32 tray (A)
BAND_AT = "above"  # "above" the cameras (default) or "below" them (concept v0's chin; hits the wrist link)
MARGIN = 2.5  # plate edge beyond the outer mounting holes
CAM_CENTRE = (2.3, 0.0, 60.9)  # mid-plate centre of the camera zone (ElRobot mount, measured)

MIC_D = 14.0  # * INMP441 breakout: the common round board is 14 mm across; a square one also fits the pad
MIC_Y = {"A": -14.0, "B": 0.0}  # board centre across the plate (A: beside the ESP32 tray)
MIC_PORT_D = 3.0  # hole through the plate in front of the microphone's sound port
MIC_FLARE_D = 7.0  # the hole widens to this on the front face, so the plate does not act as a tube
TAPE_T = 0.8  # double-sided foam tape under the microphone and the ESP32

ESP32 = (23.5, 18.0, 1.0)  # * Waveshare ESP32-S3-Zero: length, width, PCB thickness. No mounting holes.
TRAY_GAP = 0.3  # clearance around the board inside the tabs
TAB = (1.2, 4.0, 2.4)  # corner tab wall thickness, leg length, height above the floor

# ElRobot foot (measured from CameraMount_square_27mm.stl). The flange is a tapered key that slides into the
# gripper's slot (narrow end first) and is locked by two M3 screws; the stalk root is an arrow that leaves
# both screw holes open from above.
FLANGE_OUTLINE = [(-0.41, -7.29), (0.08, -7.89), (10.05, -9.82), (12.01, -8.2), (12.01, 8.2), (10.05, 9.82), (0.08, 7.89), (-0.41, 7.29)]
FLANGE_T = 2.5
FOOT_HOLES = [(9.3, 7.0), (9.3, -7.0)]
FOOT_HOLE_D = 3.48
LIP_W = 20.0  # width of the stalk's lip behind the plate's lower edge
STALK_ROOT = [(-0.41, -7.9), (2.3, -7.9), (9.9, 0.0), (2.3, 7.9), (-0.41, 7.9)]  # back-left, front, back-right

t = radians(TILT_DEG)
UP = cq.Vector(sin(t), 0, cos(t))  # along the plate, upward
LOOK = cq.Vector(cos(t), 0, -sin(t))  # lens direction (plate normal, front side)
SIDE = cq.Vector(0, 1, 0)
C = cq.Vector(*CAM_CENTRE)
WIDTH = BASELINE + HOLE_PITCH + 2 * (MARGIN + HOLE_D / 2 + 1.0)


def s_top(v: str) -> float:
    return CAM_ZONE / 2 + (BAND[v] if BAND_AT == "above" else 0.0)


def s_bot(v: str) -> float:
    return -CAM_ZONE / 2 - (BAND[v] if BAND_AT == "below" else 0.0)


def band(v: str) -> tuple[float, float]:
    """(lower, upper) edge of the microphone band along UP."""
    return (CAM_ZONE / 2, s_top(v)) if BAND_AT == "above" else (s_bot(v), -CAM_ZONE / 2)


def at(s: float, y: float, n: float = 0.0) -> cq.Vector:
    """Point on the plate: s along UP, y along SIDE, n along LOOK (0 = mid-plate)."""
    return C + UP * s + SIDE * y + LOOK * n


def plate_plane(s: float = 0.0, n: float = 0.0) -> cq.Plane:
    return cq.Plane(origin=at(s, 0, n), xDir=SIDE, normal=LOOK)


def back_plane(s: float, y: float) -> cq.Plane:
    """On the back face of the plate, normal pointing away from it, x along UP."""
    return cq.Plane(origin=at(s, y, -PLATE_T / 2), xDir=UP, normal=-LOOK)


def mic_centre(v: str) -> tuple[float, float]:
    """Microphone port centre (s, y), in the middle of the band's height."""
    lo, hi = band(v)
    return (lo + hi) / 2, MIC_Y[v]


def esp_centre(v: str) -> tuple[float, float]:
    """Tray centre (s, y) for arrangement A: right of the microphone, board length along UP."""
    w = ESP32[1] + 2 * (TRAY_GAP + TAB[0])
    return band(v)[1] - 1.0 - (ESP32[0] + 2 * (TRAY_GAP + TAB[0])) / 2, WIDTH / 2 - 2.0 - w / 2


def corner_tabs(length: float, width: float) -> cq.Workplane:
    """Four L-shaped tabs around a length x width board, in a local XY plane, rising along +z from z = 0."""
    T, leg, h = TAB
    gx, gy = length / 2 + TRAY_GAP, width / 2 + TRAY_GAP
    tabs = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            a = cq.Workplane("XY").center(sx * (gx + T / 2), sy * (gy + T - leg / 2)).rect(T, leg).extrude(h)
            b = cq.Workplane("XY").center(sx * (gx + T - leg / 2), sy * (gy + T / 2)).rect(leg, T).extrude(h)
            tabs = a.union(b) if tabs is None else tabs.union(a).union(b)
    return tabs


def placed(wp: cq.Workplane, plane: cq.Plane) -> cq.Workplane:
    return cq.Workplane().add(wp.val().moved(cq.Location(plane)))


def plate(v: str) -> cq.Workplane:
    sb, st = s_bot(v), s_top(v)
    body = (
        cq.Workplane(plate_plane((st + sb) / 2, -PLATE_T / 2))
        .rect(WIDTH, st - sb)
        .extrude(PLATE_T)
        .edges(cq.selectors.ParallelDirSelector(LOOK)).fillet(3.0)
    )
    for y in (-BASELINE / 2, BASELINE / 2):
        cam = cq.Workplane(plate_plane(0, -PLATE_T / 2)).center(y, 0)
        window = cam.rect(WINDOW[1], WINDOW[0]).extrude(PLATE_T).edges(cq.selectors.ParallelDirSelector(LOOK)).chamfer(4.0)
        holes = cam.rect(HOLE_PITCH, HOLE_PITCH, forConstruction=True).vertices().circle(HOLE_D / 2).extrude(PLATE_T)
        body = body.cut(window).cut(holes)

    # Microphone: a port hole through the plate, flared on the front. The board is taped to the back, port over the hole.
    ms, my = mic_centre(v)
    port = cq.Workplane(plate_plane(ms, -PLATE_T / 2)).center(my, 0).circle(MIC_PORT_D / 2).extrude(PLATE_T)
    flare = cq.Solid.makeCone(MIC_PORT_D / 2, MIC_FLARE_D / 2, PLATE_T / 2, pnt=at(ms, my, 0), dir=LOOK)
    body = body.cut(port).cut(cq.Workplane().add(flare))

    if v == "A":
        es, ey = esp_centre(v)
        body = body.union(placed(corner_tabs(ESP32[0], ESP32[1]), back_plane(es, ey)))
    return body


def stalk(v: str) -> cq.Workplane:
    """Loft from ElRobot's stalk root to the plate's bottom edge."""
    z0 = FLANGE_T
    root = cq.Wire.makePolygon([cq.Vector(x, y, z0) for x, y in STALK_ROOT], close=True)
    w = WIDTH / 2 - 6.0
    wb = LIP_W / 2  # the lip behind the plate is only this wide, so the camera cables can pass beside it
    s, front, back = s_bot(v) + 0.5, PLATE_T / 2, -PLATE_T / 2 - 6.0  # a 6 mm lip behind the plate
    top = cq.Wire.makePolygon(
        [at(s, -wb, back), at(s, -w, front), at(s, 0, front), at(s, w, front), at(s, wb, back)], close=True
    )
    return cq.Workplane().add(cq.Solid.makeLoft([root, top], True))


def foot() -> cq.Workplane:
    f = cq.Workplane("XY").polyline(FLANGE_OUTLINE).close().extrude(FLANGE_T)
    return f.cut(cq.Workplane("XY").pushPoints(FOOT_HOLES).circle(FOOT_HOLE_D / 2).extrude(FLANGE_T))


def mount(v: str = "B") -> cq.Workplane:
    return foot().union(stalk(v)).union(plate(v))


def esp32_board(plane: cq.Plane, floor: float = 0.0) -> cq.Workplane:
    """ESP32-S3-Zero placeholder on a plane (x along the board length, USB-C at -x): tape, PCB, module, USB-C."""
    L, W, T = ESP32
    tape = TAPE_T
    pcb = cq.Workplane("XY").workplane(offset=floor + tape).rect(L, W).extrude(T)
    module = cq.Workplane("XY").workplane(offset=floor + tape + T).center(3.0, 0).rect(13, 13).extrude(2.2)
    usb = cq.Workplane("XY").workplane(offset=floor + tape + T).center(-L / 2 + 3.2, 0).rect(7.5, 9.0).extrude(3.2)
    return placed(pcb.union(module).union(usb), plane)


def placeholders(v: str = "B") -> dict[str, cq.Workplane]:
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
    ms, my = mic_centre(v)
    pcb = cq.Workplane(back_plane(ms, my)).workplane(offset=TAPE_T).circle(MIC_D / 2).extrude(1.6)
    can = cq.Workplane(back_plane(ms, my)).workplane(offset=TAPE_T + 1.6).rect(4.7, 3.8).extrude(1.0)
    parts["mic"] = pcb.union(can)
    if v == "A":
        es, ey = esp_centre(v)
        parts["esp32"] = esp32_board(back_plane(es, ey))
    return parts


if __name__ == "__main__":
    out = Path(__file__).parent / "build"
    out.mkdir(exist_ok=True)
    for v, name in (("A", "wrist_mount_A_esp_on_mount"), ("B", "wrist_mount_B_esp_on_forearm")):
        m = mount(v)
        cq.exporters.export(m, str(out / f"{name}.step"))
        cq.exporters.export(m, str(out / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)
        for part, shape in placeholders(v).items():
            cq.exporters.export(shape, str(out / f"preview_{v}_{part}.stl"), tolerance=0.1)
        bb = m.val().BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, volume {m.val().Volume() / 1000:.1f} cm3, "
              f"valid {m.val().isValid()}, width {WIDTH:.1f} mm, lens centre {at(0, 0).z:.1f} mm above the pad")
