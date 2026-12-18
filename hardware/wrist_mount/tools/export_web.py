"""Export the arm, both sensor arrangements and the cable route sketch to build/web/models.json.

The page (build/web/index.html) runs the kinematics itself, so the JSON carries the joint chain, the link
meshes in their link frames, the printed and bought parts in the frame of the link that carries them, and
cable anchor points (with an outward normal each) on every link the cables cross.
Meshes are thinned by vertex clustering and packed as base64 int16 (0.1 mm) / uint16 arrays.

Run: pixi run -e cad python hardware/wrist_mount/tools/export_web.py
"""

import base64
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parents[1]))
import arm  # noqa: E402
import wrist_mount as wm  # noqa: E402

OUT = arm.BUILD / "web/models.json"


def cluster(m: trimesh.Trimesh, h: float):
    q = np.round(m.vertices / h).astype(np.int64)
    _, idx, inv = np.unique(q, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    v = np.zeros((len(idx), 3))
    np.add.at(v, inv, m.vertices)
    v /= np.bincount(inv)[:, None]
    f = inv[m.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    _, keep = np.unique(np.sort(f, axis=1), axis=0, return_index=True)
    return v, f[np.sort(keep)]


def pack(m: trimesh.Trimesh, h: float | None) -> dict:
    v, f = cluster(m, h) if h else (m.vertices, m.faces)
    assert len(v) < 65536
    vi = np.round(v * 10000).astype(np.int16)  # 0.1 mm
    return {"v": base64.b64encode(vi.tobytes()).decode(), "f": base64.b64encode(f.astype(np.uint16).tobytes()).decode()}


def load(path, T) -> trimesh.Trimesh:
    m = trimesh.load(path, force="mesh")
    m.apply_transform(T)
    return m


def anchor(link: str, axis_pt_mm, side_world, lift_mm=4.0) -> dict:
    """Point on a link's surface, seen from side_world (home pose) toward axis_pt, lifted lift_mm off it."""
    mesh = arm.visual(link)
    R = arm.link_T(link, {})[:3, :3]
    d = R.T @ (np.asarray(side_world) / np.linalg.norm(side_world))
    p = np.asarray(axis_pt_mm) / 1000
    hit, _, _ = mesh.ray.intersects_location([p + d * 0.3], [-d], multiple_hits=False)
    s = hit[0] if len(hit) else p
    return {"link": link, "p": (s + d * lift_mm / 1000).round(5).tolist(), "n": d.round(4).tolist()}


def fixed(link: str, T_part_to_link, p_mm, n) -> dict:
    p = T_part_to_link @ np.r_[np.asarray(p_mm, float), 1.0]
    nn = T_part_to_link[:3, :3] @ np.asarray(n, float)
    return {"link": link, "p": p[:3].round(5).tolist(), "n": (nn / np.linalg.norm(nn)).round(4).tolist()}


def strap() -> trimesh.Trimesh:
    """12 mm hook-and-loop strap around the forearm at the cradle (forearm frame, m). The forearm's
    cross-section is a flat hexagon (measured from the URDF mesh); over the cradle the strap runs in its groove."""
    from shapely.geometry import Polygon

    zc, yt = arm.CRADLE_ORIGIN_MM[2], arm.CRADLE_ORIGIN_MM[1]
    hexa = Polygon([(37.3, 15), (48.3, 0), (37.3, -15), (-4, -15), (-15, 0), (-4, 15)])  # (z, y), mm
    over = Polygon([(zc - 16, yt), (zc + 16, yt), (zc + 16, yt + 1.6), (zc - 16, yt + 1.6)])  # cradle groove
    core = hexa.union(over).buffer(0.4, join_style=2)
    ring = core.buffer(1.4, join_style=2).difference(core)
    m = trimesh.creation.extrude_polygon(ring, 12.0)  # extruded along +z of the polygon frame
    # polygon (u=z, v=y, w=extrusion) -> forearm (x=w, y=v, z=u)
    T = np.array([[0, 0, 1, arm.CRADLE_ORIGIN_MM[0] - 6.0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    m.apply_transform(T)
    m.apply_scale(0.001)
    return m


def main():
    B = arm.BUILD
    mc, cf = arm.mount_to_carriage(), arm.cradle_to_forearm()
    meshes = []

    def add(group, link, mesh, color, h=None):
        meshes.append({"group": group, "link": link, "color": color, **pack(mesh, h)})

    for n in arm.ARM:
        add("arm", n, arm.visual(n), "servo" if n in ("gripper_pinion",) else "arm", 0.002 if n in ("base", "turret") else 0.0015)
    for v, name in (("A", "wrist_mount_A_esp_on_mount"), ("B", "wrist_mount_B_esp_on_forearm")):
        add(v, "gripper_carriage", load(B / f"{name}.stl", mc), "print", 0.0006)
        add(v, "gripper_carriage", load(B / f"preview_{v}_camera_boards.stl", mc), "pcb")
        add(v, "gripper_carriage", load(B / f"preview_{v}_lenses.stl", mc), "lens")
        add(v, "gripper_carriage", load(B / f"preview_{v}_mic.stl", mc), "mic")
    add("A", "gripper_carriage", load(B / "preview_A_esp32.stl", mc), "esp")
    add("B", "forearm", load(B / "forearm_esp_cradle.stl", cf), "print", 0.0006)
    add("B", "forearm", load(B / "preview_B_esp32.stl", cf), "esp")
    add("B", "forearm", strap(), "strap")

    # Cable anchors. "Top" is the side the mount faces at the home pose; the bundle runs along it.
    top = arm.link_T("gripper_carriage", {})[:3, :3] @ [0, 1, 0]
    back = np.array([-1.0, 0, 0])  # back of the upper arm and turret (the forearm points +x at home)
    lat = np.cross(top, [1, 0, 0]) if abs(top[0]) < 0.9 else np.array([0, 1.0, 0])
    lat /= np.linalg.norm(lat)
    mic_pad = lambda v: fixed("gripper_carriage", mc, list(wm.at(*wm.mic_centre(v), -wm.PLATE_T / 2 - 4)), [-1, 0, 0])  # noqa: E731
    # The piezo disc sits on the outer face of the jaw on the ESP32 tray's side (jaw_b opens toward world +y at home).
    piezo = anchor("jaw_b", [-2, 0, 0], [0, 1.0, 0], lift_mm=1.5)
    j6 = [0, 0, -8]  # on the gripper roll axis, near the wrist
    chain_top = lambda off: [  # noqa: E731  wrist -> forearm, on the top side, shifted sideways by off
        anchor("gripper_carriage", j6, top + off * lat),
        anchor("wrist", [-45, 0, 16.6], top + off * lat),
        anchor("wrist", [-10, 0, 16.6], top + off * lat),
        anchor("roll_link", [0, 0, -30], top + off * lat),
        anchor("forearm", [-76, 0, 16.6], top + off * lat),
    ]
    stalk_back = lambda y: fixed("gripper_carriage", mc, [-7, y, 8], [-1, 0, 0.3])  # noqa: E731
    plate_low = lambda y: fixed("gripper_carriage", mc, list(wm.at(wm.s_bot("B") + 2, y, -wm.PLATE_T / 2 - 7)), [-1, 0, 0])  # noqa: E731
    down_arm = [
        anchor("forearm", [-6, 0, 16.6], top + 0.25 * lat),
        anchor("upper_arm", [95, 28, 16], back),
        anchor("upper_arm", [30, 8, 16], back),
        anchor("turret", [0, 5, 45], back),
        anchor("base", [37, 35, 5], back),
    ]
    cradle_lip = fixed("forearm", cf, [-15.5, 0, 6.0], [0, 0, 1])
    cradle_pad = fixed("forearm", cf, [-8, 9.5, 5.6], [0, 0, 1])
    cradle_usb = fixed("forearm", cf, [16, 0, 6.5], [0, 0, 1])
    esp_a = wm.esp_centre("A")
    a_esp_pad = fixed("gripper_carriage", mc, list(wm.at(esp_a[0] + 6, esp_a[1] - 9.5, -wm.PLATE_T / 2 - 2)), [-1, 0, 0])
    a_esp_usb = fixed("gripper_carriage", mc, list(wm.at(esp_a[0] - wm.ESP32[0] / 2 - 3, esp_a[1], -wm.PLATE_T / 2 - 4)), [-1, 0, 0])
    cables = {
        "A": [
            {"name": "Microphone to ESP32, 5 wires, ~4 cm", "kind": "sig", "pts": [mic_pad("A"), a_esp_pad]},
            {"name": "Piezo to ESP32, shielded pair, ~15 cm", "kind": "sig", "pts": [piezo, plate_low(26), a_esp_pad]},
            {"name": "USB bundle: 2 cameras + ESP32", "kind": "usb3", "pts": [a_esp_usb, plate_low(10), stalk_back(4)] + chain_top(0.25) + down_arm},
        ],
        "B": [
            {"name": "Microphone to ESP32, 5 wires, ~40 cm", "kind": "sig",
             "pts": [mic_pad("B"), plate_low(-2), stalk_back(-4)] + chain_top(-0.25) + [cradle_lip, cradle_pad]},
            {"name": "Piezo to ESP32, shielded pair, ~50 cm", "kind": "sig",
             "pts": [piezo, plate_low(14), stalk_back(-4)] + chain_top(-0.25) + [cradle_lip, cradle_pad]},
            {"name": "USB bundle: 2 cameras", "kind": "usb2", "pts": [plate_low(10), stalk_back(4)] + chain_top(0.25) + [down_arm[0]]},
            {"name": "USB bundle: 2 cameras + ESP32", "kind": "usb3", "pts": [cradle_usb] + down_arm},
        ],
    }
    lens_c = list(wm.at(0, 0, wm.PLATE_T / 2 + 12))
    tag = lambda text, link, T, q: {"text": text, **fixed(link, T, q, [0, 0, 1])}  # noqa: E731
    tags = {
        "A": [tag("Stereo pair", "gripper_carriage", mc, lens_c),
              tag("Microphone", "gripper_carriage", mc, list(wm.at(*wm.mic_centre("A"), -wm.PLATE_T / 2 - 6))),
              {"text": "Piezo disc, on the jaw", **piezo},
              tag("ESP32-S3 on the mount", "gripper_carriage", mc, list(wm.at(esp_a[0], esp_a[1], -wm.PLATE_T / 2 - 6)))],
        "B": [tag("Stereo pair", "gripper_carriage", mc, lens_c),
              tag("Microphone", "gripper_carriage", mc, list(wm.at(*wm.mic_centre("B"), -wm.PLATE_T / 2 - 6))),
              {"text": "Piezo disc, on the jaw", **piezo},
              tag("ESP32-S3 cradle + strap", "forearm", cf, [0, 0, 10])],
    }
    chain = []
    for jn in ["base_fixed"] + arm.JOINTS + ["gripper", "jaw_a_slide", "jaw_b_slide"]:
        j = arm.joints[jn]
        o = j.find("origin")
        ax = j.find("axis")
        chain.append({
            "name": jn, "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
            "xyz": [float(x) for x in o.get("xyz").split()], "rpy": [float(x) for x in o.get("rpy").split()],
            "axis": [float(x) for x in ax.get("xyz").split()] if ax is not None else [0, 0, 1],
            "limits": list(arm.limits(jn)) if j.find("limit") is not None else None,
        })
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"chain": chain, "meshes": meshes, "cables": cables, "tags": tags}, separators=(",", ":")))
    print(f"wrote {OUT} ({OUT.stat().st_size / 1024:.0f} KB, {sum(len(base64.b64decode(m['f'])) // 6 for m in meshes)} triangles)")
    print("top side at home (world):", np.round(top, 3), " lateral:", np.round(lat, 3))


if __name__ == "__main__":
    main()
