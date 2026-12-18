"""Forearm cradle for the ESP32-S3-Zero (arrangement B): keeps the microcontroller off the wrist.

It sits on the flat top face of Elbo's forearm (the ElRobot forearm), between the elbow and the roll-servo
housing, and is held by one 12 mm hook-and-loop cable strap that runs through the groove underneath and around
the forearm. No holes in the arm, no glue. The ESP32 sits between four corner tabs on a square of removable
double-sided foam tape; its USB-C end points to the elbow, so its cable runs down the arm with the camera cables.

Frame (mm): origin on the forearm's top face under the cradle centre, +x along the forearm toward the elbow,
+z up out of the face. tools/arm.py places it in the forearm link frame.

Run: pixi run -e cad python hardware/wrist_mount/forearm_cradle.py
"""

from pathlib import Path

import cadquery as cq

from wrist_mount import ESP32, TAB, TRAY_GAP, corner_tabs, esp32_board

BASE = (28.0, 30.0, 3.5)  # along the forearm, across it, thickness; the free face is 28 x 36 mm
STRAP = (13.0, 1.6)  # groove for a 12 mm hook-and-loop strap: width (along the forearm), depth
TIE_SLOT = (5.0, 2.0)  # slot in the wrist-side lip for a small zip tie: strain relief for the sensor cable


def cradle() -> cq.Workplane:
    L, W, H = BASE
    body = cq.Workplane("XY").rect(L, W).extrude(H).edges("|Z").fillet(3.0)
    # Strap groove across the underside (the strap wraps around the forearm's cross-section).
    body = body.cut(cq.Workplane("XY").rect(STRAP[0], W + 2).extrude(STRAP[1]))
    body = body.union(corner_tabs(ESP32[0], ESP32[1]).translate((0, 0, H)))
    # Lip on the wrist side (-x) with a slot, so the microphone and piezo cable can be tied down before it reaches the board.
    lip = cq.Workplane("XY").center(-L / 2 + 1.5, 0).rect(3.0, 12.0).extrude(H + 5.0).edges("|X and >Z").fillet(1.2)
    slot = cq.Workplane("YZ").workplane(offset=-L / 2 - 1).center(0, H + 2.5).rect(*TIE_SLOT).extrude(5.0)
    return body.union(lip).cut(slot)


def board() -> cq.Workplane:
    return esp32_board(cq.Plane(origin=(0, 0, BASE[2]), xDir=(-1, 0, 0), normal=(0, 0, 1)))  # USB-C toward the elbow (+x)


if __name__ == "__main__":
    out = Path(__file__).parent / "build"
    out.mkdir(exist_ok=True)
    c = cradle()
    cq.exporters.export(c, str(out / "forearm_esp_cradle.step"))
    cq.exporters.export(c, str(out / "forearm_esp_cradle.stl"), tolerance=0.05, angularTolerance=0.1)
    cq.exporters.export(board(), str(out / "preview_B_esp32.stl"), tolerance=0.1)
    bb = c.val().BoundingBox()
    print(f"forearm_esp_cradle: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, volume {c.val().Volume() / 1000:.2f} cm3, "
          f"valid {c.val().isValid()}; tabs fit a {ESP32[0]} x {ESP32[1]} board with {TRAY_GAP} mm gap, tab wall {TAB[0]} mm")
