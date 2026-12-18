"""Sweep Elbo's joints over their full URDF ranges and report where the printed sensor parts touch the arm.

For each pair (new part, arm link) only the joints between them are swept. Surfaces are sampled every
SPACING mm and a pose counts as contact when the two samples come closer than CONTACT mm. The same sweep is
run for the bare gripper (no mount), so poses where the arm already hits itself are not blamed on the mount.

Run after wrist_mount.py and forearm_cradle.py:
  pixi run -e cad python hardware/wrist_mount/tools/check_motion.py
"""

import itertools
import sys
import warnings

import numpy as np
import trimesh
from scipy.spatial import cKDTree

sys.path.insert(0, str(__import__("pathlib").Path(__file__).parent))
import arm  # noqa: E402

SPACING = 1.5  # mm
CONTACT = 2.0  # mm
STEP_DEG = 7.5  # sweeps over one or two joints
STEP_DEG_3 = 15.0  # sweeps over three joints


def load(path, T) -> trimesh.Trimesh:
    m = trimesh.load(path, force="mesh")
    m.apply_transform(T)
    return m


def pts(mesh: trimesh.Trimesh) -> np.ndarray:
    """Surface samples about SPACING apart (fewer than asked for is normal: even sampling rejects close pairs)."""
    n = int(mesh.area * 1e6 / SPACING**2)
    return trimesh.sample.sample_surface_even(mesh, max(n, 200), radius=SPACING * 0.7e-3, seed=0)[0]


def grid(names):
    step = np.radians(STEP_DEG if len(names) < 3 else STEP_DEG_3)
    axes = [np.arange(*arm.limits(n), step).tolist() + [arm.limits(n)[1]] for n in names]
    return [dict(zip(names, v)) for v in itertools.product(*axes)]


def sweep(part_pts, part_link, other_tree, other_link, joints):
    """Fraction of poses with contact, and the minimum clearance (mm) over all poses."""
    hits, worst = 0, np.inf
    poses = grid(joints)
    for q in poses:
        T = np.linalg.inv(arm.link_T(other_link, q)) @ arm.link_T(part_link, q)  # part frame -> other link frame
        d, _ = other_tree.query(part_pts @ T[:3, :3].T + T[:3, 3], distance_upper_bound=0.05)
        m = d.min() * 1000
        worst = min(worst, m)
        hits += m < CONTACT
    return hits / len(poses), worst, len(poses)


def main():
    B = arm.BUILD
    mc, cf = arm.mount_to_carriage(), arm.cradle_to_forearm()
    gripper = trimesh.util.concatenate([arm.visual("gripper_carriage")] + [
        load_link(n) for n in ("jaw_a", "jaw_b")])
    parts = {
        "mount A (ESP32 on mount)": trimesh.util.concatenate([load(B / f, mc) for f in (
            "wrist_mount_A_esp_on_mount.stl", "preview_A_camera_boards.stl", "preview_A_lenses.stl",
            "preview_A_mic.stl", "preview_A_esp32.stl")]),
        "mount B (ESP32 on forearm)": trimesh.util.concatenate([load(B / f, mc) for f in (
            "wrist_mount_B_esp_on_forearm.stl", "preview_B_camera_boards.stl", "preview_B_lenses.stl", "preview_B_mic.stl")]),
        "bare gripper (reference)": gripper,
    }
    cradle = trimesh.util.concatenate([load(B / "forearm_esp_cradle.stl", cf), load(B / "preview_B_esp32.stl", cf)])
    trees = {n: cKDTree(pts(arm.visual(n))) for n in ("upper_arm", "forearm", "roll_link", "wrist", "turret", "base")}
    trees["forearm+cradle"] = cKDTree(np.vstack([pts(arm.visual("forearm")), pts(cradle)]))

    print(f"Contact = surfaces closer than {CONTACT} mm; joints stepped every {STEP_DEG} deg ({STEP_DEG_3} deg for three-joint sweeps) over the URDF limits.\n")
    print("Gripper end (moves with joint_6) against the links behind it:")
    for name, mesh in parts.items():
        p = pts(mesh)
        for other, joints in (("wrist", ["joint_6"]), ("roll_link", ["joint_5", "joint_6"]),
                              ("forearm+cradle" if "B" in name else "forearm", ["joint_4", "joint_5", "joint_6"])):
            frac, worst, n = sweep(p, "gripper_carriage", trees[other], other.split("+")[0], joints)
            print(f"  {name:28s} vs {other:15s} over {'+'.join(joints):24s}: contact in {frac * 100:5.1f}% of {n} poses, "
                  + (f"closest {worst:5.1f} mm" if np.isfinite(worst) else "closest > 50 mm")
                  + ("  (adjacent links: they meet at the joint, expected)" if name.startswith("bare") and other == "wrist" else ""))
    print("\nForearm cradle (moves with the forearm) against the links around it:")
    pc = pts(cradle)
    pf = pts(arm.visual("forearm"))
    for other, joints in (("upper_arm", ["joint_3"]), ("turret", ["joint_2", "joint_3"]), ("base", ["joint_2", "joint_3"])):
        frac, worst, n = sweep(pc, "forearm", trees[other], other, joints)
        print(f"  cradle  vs {other:10s} over {'+'.join(joints):16s}: contact in {frac * 100:5.1f}% of {n} poses, closest "
              + (f"{worst:5.1f} mm" if np.isfinite(worst) else "> 50 mm"))
    # The forearm itself against the same links, for reference (it touches the upper arm at the elbow by design).
    for other, joints in (("turret", ["joint_2", "joint_3"]), ("base", ["joint_2", "joint_3"])):
        frac, worst, n = sweep(pf, "forearm", trees[other], other, joints)
        print(f"  forearm vs {other:10s} over {'+'.join(joints):16s}: contact in {frac * 100:5.1f}% of {n} poses (reference)")


def load_link(name):
    """A link's mesh in the gripper_carriage frame at the zero pose (for the jaws)."""
    m = arm.visual(name)
    m.apply_transform(np.linalg.inv(arm.link_T("gripper_carriage", {})) @ arm.link_T(name, {}))
    return m


if __name__ == "__main__":
    main()
